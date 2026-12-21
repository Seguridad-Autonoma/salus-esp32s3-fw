#!/usr/bin/env python3
"""Local browser wizard for BMI088 calibration. Never sends actuator commands."""
import argparse
from copy import deepcopy
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import secrets
import threading
import time
import webbrowser

from imu_calibration import capture
from salus_imu_calibration.domain import (
    G, POSES, identity, summarize, calibrate_gyro, calibrate_accel, sensor_check, apply_profile, validate_profile,
)
from salus_imu_calibration.storage import save_new, load_json
from usb_diagnostics import read_diagnostic, decode_imu

DEFAULT_PORT = ''


def validate_pose(data):
    stats = summarize(data)
    pose = data['pose']
    if pose != 'stationary':
        axis = 'xyz'.index(pose[0])
        expected = G if pose[1] == '+' else -G
        mean = stats['accel']['mean']
        if abs(mean[axis]-expected) > 1.5 or any(abs(mean[i]) > 1.5 for i in range(3) if i != axis):
            raise ValueError(f'{pose}: wrong face/sign or excessive tilt')
    return stats


def friendly_error(error):
    text = str(error)
    cases = (
        ('wrong face/sign', 'La posición no coincide o está demasiado inclinada. Comprueba el eje y repite este paso.'),
        ('movement/vibration', 'Se detectó movimiento o vibración. Apoya bien la placa y repite este paso.'),
        ('Temperature changed', 'La temperatura aún cambia. Espera a que se estabilice y repite este paso.'),
        ('differ by more than 5', 'Las posiciones se capturaron a temperaturas distintas. Deja estabilizar y repite las seis posiciones.'),
        ('fit residual', 'Las posiciones no encajan con el ajuste. Revisa la posición indicada y vuelve a capturarla.'),
        ('No diagnostic response', 'La placa no respondió. Comprueba alimentación, USB y que no haya otro monitor abierto; repite el paso.'),
        ('sample gap', 'Hubo una interrupción en los datos. Cierra otros consumidores USB y repite el paso.'),
        ('Cancelled', 'Captura cancelada. Puedes repetirla cuando estés listo.'),
    )
    return next((message for key, message in cases if key in text),
                'No se pudo completar. Revisa la conexión y deja la placa inmóvil antes de repetir.')


def error_report(error, captures, attempted_pose=None):
    """Expose actionable pose context without relaxing calibration limits."""
    text = str(error)
    pose = next((p for p in POSES if text.startswith(p+':')), None)
    result = dict(message=friendly_error(error), detail=text, pose=pose or attempted_pose)
    if pose and ('fit residual' in text or 'wrong face/sign' in text):
        axis = 'xyz'.index(pose[0])
        others = [a.upper() for a in 'xyz' if a != pose[0]]
        sign = '+' if pose[1] == '+' else '−'
        result['message'] = (
            f'Revisa {pose.upper()}: la captura puede estar quieta pero inclinada. '
            f'Pulsa Comprobar lectura y posición; busca {pose[0].upper()} cerca de '
            f'{sign}9,8 m/s² y {"/".join(others)} cerca de cero '
            '(como guía, dentro de ±0,15 m/s²). Apoya la placa sin moverla, '
            f'pulsa Repetir {pose} y después Validar y guardar perfil. '
            'No hace falta empezar de cero. Si persiste, revisa también la posición opuesta.')
        if pose in captures:
            mean = summarize(captures[pose])['accel']['mean']
            result['message'] += ' Promedio guardado: '+', '.join(
                f'{a.upper()}={v:+.3f}' for a, v in zip('xyz', mean))+' m/s².'
        if 'fit residual' in text:
            result['message'] += (' La captura pasó la comprobación individual; '
                                  'el ajuste final compara las seis posiciones y todavía no pasó.')
    return result


class Wizard:
    def __init__(self, output, serial_factory=None, profile=None):
        self.output = Path(output).resolve()
        self.serial_factory = serial_factory
        self.lock = threading.Lock()
        self.cancel = threading.Event()
        self.captures = {}
        self.session_identity = None
        self.state = dict(busy=False, message='Conecta la placa y comprueba la lectura.',
                          progress=0, steps={}, latest=None, error=None, profile=None,
                          directory=str(self.output), viewing=False, history=[], viewer=None)
        if profile is not None:
            data = load_json(profile)
            validate_profile(data, data['device_id'])
            self.state['profile'] = str(Path(profile).resolve())

    def snapshot(self):
        with self.lock:
            return deepcopy(self.state)

    def update(self, **values):
        with self.lock:
            self.state.update(values)

    def start(self, action, settings):
        if action not in ('preview', 'capture', 'finish', 'live'):
            raise ValueError('Acción desconocida')
        settings = dict(settings)
        identity(settings.get('device_id'))
        if action != 'finish' and (not isinstance(settings.get('port'), str) or not settings['port'].startswith('/dev/')):
            raise ValueError('Selecciona un puerto /dev/ de la placa')
        if action == 'capture' and settings.get('pose') not in (*POSES, 'stationary'):
            raise ValueError('Posición desconocida')
        if action == 'capture' and settings.get('warmup') not in (0, 60):
            raise ValueError('Calentamiento no válido')
        with self.lock:
            if self.state['busy']:
                raise ValueError('Hay una operación en curso')
            if self.session_identity and self.session_identity != (settings.get('port'), settings['device_id']):
                raise ValueError('La sesión pertenece a otra placa/puerto. Reinicia la aplicación para cambiar de placa.')
            self.state.update(busy=True, error=None, progress=0, message='Preparando…')
        self.cancel.clear()
        threading.Thread(target=self.run, args=(action, settings), daemon=True).start()

    def sleep(self, seconds):
        if self.cancel.wait(max(0, seconds)):
            raise ValueError('Cancelled')

    def run(self, action, settings):
        try:
            if action == 'finish':
                self.finish(settings)
            else:
                factory = self.serial_factory
                if factory is None:
                    import serial
                    factory = serial.Serial
                with factory(settings['port'], 115200, timeout=.05, write_timeout=1, exclusive=True) as link:
                    if action == 'live':
                        self.watch(link, settings)
                    elif action == 'preview':
                        sample = decode_imu(read_diagnostic(link, 2))
                        sensor_check(sample)
                        if not all(sample[k]['valid'] and not sample[k]['saturated'] for k in ('accel', 'gyro')):
                            raise ValueError('Invalid or saturated IMU data')
                        self.update(latest=sample, message='Lectura recibida. Es una muestra puntual; no certifica inmovilidad.', progress=100)
                    else:
                        self.collect(link, settings)
        except Exception as error:
            self.update(error=error_report(error, self.captures, settings.get('pose') if action == 'capture' else None),
                        message=('Visor interrumpido. Se conserva la última lectura; pulsa Iniciar visor para reintentar.'
                                 if action == 'live' else 'Paso sin completar. Puedes repetirlo; los resultados previos se conservan.'))
        finally:
            self.update(busy=False, viewing=False)

    def watch(self, link, settings):
        profile_path = self.snapshot()['profile']
        profile = load_json(profile_path) if profile_path else None
        if profile is not None:
            validate_profile(profile, settings['device_id'])
        self.update(viewing=True, history=[], viewer=None, message='Visor en vivo. Puedes mover la placa; detén el visor antes de calibrar.')
        started = time.monotonic()
        previous = None
        while not self.cancel.is_set():
            tick = time.monotonic()
            sample = decode_imu(read_diagnostic(link, 2, timeout=1))
            sensor_check(sample)
            for key in ('accel', 'gyro'):
                if not sample[key]['valid'] or sample[key]['saturated'] or not 0 <= sample[key]['age_us'] <= 50000:
                    raise ValueError('Invalid, stale or saturated IMU data')
            if not all(math.isfinite(v) for key, unit in (('accel', 'm_s2'), ('gyro', 'rad_s')) for v in sample[key][unit]):
                raise ValueError('Nonfinite IMU data')
            corrected = apply_profile(sample, profile, settings['device_id']) if profile else None
            stamp = sample['gyro']['timestamp_us']
            if previous is not None and stamp <= previous:
                self.update(history=[])
            previous = stamp
            point = dict(t=time.monotonic()-started, accel=sample['accel']['m_s2'],
                         gyro=sample['gyro']['rad_s'],
                         corrected_accel=corrected['accel']['m_s2'] if corrected else None,
                         corrected_gyro=corrected['gyro']['rad_s'] if corrected else None)
            viewer = dict(sample=sample, raw_accel=sample['accel']['raw'], raw_gyro=sample['gyro']['raw'],
                          accel_norm=math.sqrt(sum(v*v for v in sample['accel']['m_s2'])),
                          gyro_norm=math.sqrt(sum(v*v for v in sample['gyro']['rad_s'])),
                          corrected=corrected, received_at=time.time(),
                          profile_id=profile['profile_id'] if profile else None)
            with self.lock:
                self.state.update(latest=sample, viewer=viewer, history=(self.state['history']+[point])[-300:])
            if self.cancel.wait(max(0, .05-(time.monotonic()-tick))):
                break
        self.update(message='Visor detenido. Las cifras y gráficas muestran la última lectura, no datos actuales.')

    def collect(self, link, settings):
        pose = settings['pose']
        warmup = settings['warmup']
        for remaining in range(warmup, 0, -1):
            self.update(message=f'Calentamiento: {remaining} s. Mantén la placa quieta.',
                        progress=100*(warmup-remaining)/(warmup+10))
            self.sleep(1)
        start = time.monotonic()

        def read(port):
            if self.cancel.is_set():
                raise ValueError('Cancelled')
            sample = decode_imu(read_diagnostic(port, 2))
            self.update(latest=sample, message=f'Capturando {pose}: no muevas la placa.',
                        progress=min(99, 100*(warmup+time.monotonic()-start)/(warmup+10)))
            return sample

        # The existing capture function and quality thresholds remain authoritative.
        data = capture(link, settings['device_id'], pose, 10, read, sleep=self.sleep)
        if self.cancel.is_set():
            raise ValueError('Cancelled')
        stats = validate_pose(data)
        filename = self.output / f'{pose}-{secrets.token_hex(6)}.json'
        save_new(filename, data)
        self.captures[pose] = data
        self.session_identity = (settings['port'], settings['device_id'])
        steps = self.snapshot()['steps']
        steps[pose] = dict(path=str(filename), stats=stats)
        self.update(steps=steps, profile=None, progress=100,
                    message=f'{pose}: captura válida guardada. Puedes continuar o repetir este paso.')

    def finish(self, settings):
        needed = ['stationary', *POSES]
        missing = [pose for pose in needed if pose not in self.captures]
        if missing:
            raise ValueError('Faltan capturas: '+', '.join(missing))
        if any(data['device_id'] != settings['device_id'] for data in self.captures.values()):
            raise ValueError('La etiqueta no coincide con las capturas')
        gyro = calibrate_gyro(self.captures['stationary'])
        profile = calibrate_accel([self.captures[pose] for pose in POSES], gyro)
        filename = self.output / f'full-{profile["profile_id"]}.json'
        save_new(filename, profile)
        self.update(profile=str(filename), progress=100,
                    message='Calibración calculada y validada. Guarda el perfil y las capturas. No se escribió en la placa.')


class Server(ThreadingHTTPServer):
    daemon_threads = True


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *_args):
        pass

    def send(self, status, data, content_type='application/json'):
        body = data if isinstance(data, bytes) else json.dumps(data, allow_nan=False).encode()
        self.send_response(status)
        self.send_header('Content-Type', content_type)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.send_header('Content-Security-Policy', "default-src 'self'; script-src 'self' 'unsafe-inline'; style-src 'self' 'unsafe-inline'; frame-ancestors 'none'")
        self.end_headers()
        self.wfile.write(body)

    def allowed(self):
        return self.headers.get('Host') == f'127.0.0.1:{self.server.server_port}'

    def do_GET(self):
        if not self.allowed():
            self.send(403, {'error': 'Host no permitido'})
        elif self.path == '/':
            html = Path(__file__).with_name('imu_calibration_app.html').read_text()
            html = html.replace('__TOKEN__', self.server.token).replace('__DEFAULT_PORT__', DEFAULT_PORT)
            self.send(200, html.encode(), 'text/html; charset=utf-8')
        elif self.path == '/api/status' and self.headers.get('X-Salus-Token') == self.server.token:
            self.send(200, self.server.wizard.snapshot())
        else:
            self.send(404, {'error': 'No encontrado'})

    def do_POST(self):
        if not self.allowed() or self.headers.get('X-Salus-Token') != self.server.token:
            self.send(403, {'error': 'Solicitud no permitida'})
            return
        try:
            size = int(self.headers.get('Content-Length', '0'))
            if not 0 < size <= 4096:
                raise ValueError('Solicitud demasiado grande o vacía')
            payload = json.loads(self.rfile.read(size))
            if not isinstance(payload, dict):
                raise ValueError('Solicitud no válida')
            if self.path == '/api/cancel':
                self.server.wizard.cancel.set()
            elif self.path == '/api/start':
                self.server.wizard.start(payload['action'], payload['settings'])
            else:
                self.send(404, {'error': 'No encontrado'})
                return
            self.send(200, {'ok': True})
        except (ValueError, KeyError, TypeError) as error:
            self.send(400, {'error': str(error)})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, default=8765, help='Local HTTP port (default 8765)')
    parser.add_argument('--no-browser', action='store_true')
    parser.add_argument('--profile', type=Path, help='Existing calibration JSON for live comparison')
    parser.add_argument('--output', type=Path, default=Path(__file__).resolve().parents[1]/'calibrations',
                        help='Parent directory for unique calibration sessions')
    args = parser.parse_args()
    session = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')+'-'+secrets.token_hex(4)
    server = Server(('127.0.0.1', args.port), Handler)
    server.wizard = Wizard(args.output/session, profile=args.profile)
    server.token = secrets.token_hex(32)
    url = f'http://127.0.0.1:{server.server_port}'
    print(f'Calibración SALUS: {url}\nResultados: {server.wizard.output}\nSalir: Ctrl+C', flush=True)
    if not args.no_browser:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        server.wizard.cancel.set()
    finally:
        server.server_close()


if __name__ == '__main__':
    main()

"""Wizard state, serial decoding and HTTP boundary; no physical hardware."""
from copy import deepcopy
import json
from pathlib import Path
import struct
import sys
import tempfile
import threading
import unittest
from unittest.mock import patch
from urllib.request import Request, urlopen
from urllib.error import HTTPError

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'tools'))
from test_calibration import fixture
from imu_calibration_app import Wizard, Server, Handler, validate_pose, error_report
from usb_diagnostics import crc8, decode_imu
from salus_imu_calibration.domain import POSES, summarize
from salus_imu_calibration.storage import load_json


class AppTests(unittest.TestCase):
    def test_live_view_is_bounded_corrected_and_diagnostic_only(self):
        from salus_imu_calibration.domain import calibrate_gyro, calibrate_accel
        from salus_imu_calibration.storage import save_new
        with tempfile.TemporaryDirectory() as directory:
            profile = calibrate_accel([fixture(p) for p in POSES], calibrate_gyro(fixture()))
            path = Path(directory)/'profile.json'
            save_new(path, profile)
            wizard = Wizard(directory, profile=path)
            samples = iter(fixture()['samples'])
            with patch('imu_calibration_app.read_diagnostic', return_value=b'frame') as read, \
                 patch('imu_calibration_app.decode_imu', side_effect=lambda _: next(samples)), \
                 patch.object(wizard.cancel, 'wait', side_effect=[False]*309+[True]):
                wizard.watch(object(), dict(device_id='SALUS-003'))
            state = wizard.snapshot()
            self.assertEqual(len(state['history']), 300)
            self.assertTrue(state['viewer']['corrected']['calibrated'])
            self.assertEqual(state['viewer']['profile_id'], profile['profile_id'])
            self.assertLess(abs(state['viewer']['corrected']['gyro']['rad_s'][0]), .0001)
            self.assertTrue(all(c.args[1] == 2 for c in read.call_args_list))

    def test_live_invalid_data_stops_without_adding_point(self):
        sample = fixture()['samples'][0]
        sample['gyro']['valid'] = False
        wizard = Wizard('/tmp/unused')
        with patch('imu_calibration_app.read_diagnostic', return_value=b'frame'), \
             patch('imu_calibration_app.decode_imu', return_value=sample):
            with self.assertRaisesRegex(ValueError, 'Invalid'):
                wizard.watch(object(), dict(device_id='SALUS-003'))
        self.assertEqual(wizard.snapshot()['history'], [])

    def test_fit_error_identifies_pose_and_explains_saved_values(self):
        report = error_report(ValueError('y+: fit residual exceeds 0.35 m/s2; check placement'),
                              {'y+': fixture('y+')})
        self.assertEqual(report['pose'], 'y+')
        for phrase in ('Y+', 'X/Z', '±0,15', 'Repetir y+', 'ajuste final', 'Promedio guardado'):
            self.assertIn(phrase, report['message'])
        self.assertIn('No hace falta empezar de cero', report['message'])

    def test_generic_error_retains_attempted_pose(self):
        report = error_report(TimeoutError('No diagnostic response'), {}, 'x-')
        self.assertEqual(report['pose'], 'x-')
        self.assertIn('no respondió', report['message'])

    def test_wrong_pose_rejected_before_marking_complete(self):
        data = fixture('z+')
        data['pose'] = 'x+'
        with self.assertRaisesRegex(ValueError, 'wrong face/sign'):
            validate_pose(data)

    def test_binary_snapshot_can_feed_real_capture_validator(self):
        data = fixture('z+')
        for sample in data['samples']:
            frame = bytearray(112)
            frame[:8] = bytes([90, 16, 2, 112, 1, 7, 30, 15])
            struct.pack_into('<I', frame, 12, 1)
            struct.pack_into('<II', frame, 28, sample['accel']['sequence'], sample['gyro']['sequence'])
            struct.pack_into('<QQQ', frame, 36, sample['accel']['timestamp_us'],
                             sample['gyro']['timestamp_us'], sample['temperature']['timestamp_us'])
            struct.pack_into('<fff', frame, 72, *sample['accel']['m_s2'])
            struct.pack_into('<fff', frame, 84, *sample['gyro']['rad_s'])
            struct.pack_into('<iQ', frame, 96, 25000, sample['accel']['timestamp_us']+2000)
            frame[108] = 1
            frame[111] = crc8(frame[:-1])
            sample.update(decode_imu(frame))
        self.assertEqual(summarize(data)['samples'], 501)

    def test_capture_repeat_preserves_files_and_invalidates_profile(self):
        with tempfile.TemporaryDirectory() as directory:
            wizard = Wizard(directory)
            settings = dict(port='/dev/test', device_id='SALUS-003', pose='z+', warmup=0)
            with patch('imu_calibration_app.capture', return_value=fixture('z+')):
                wizard.collect(None, settings)
                old_path = wizard.snapshot()['steps']['z+']['path']
                wizard.update(profile='old-profile.json')
                wizard.collect(None, settings)
            state = wizard.snapshot()
            self.assertNotEqual(old_path, state['steps']['z+']['path'])
            self.assertTrue(Path(old_path).exists())
            self.assertIsNone(state['profile'])
            with self.assertRaisesRegex(ValueError, 'otra placa'):
                wizard.start('preview', dict(port='/dev/other', device_id='SALUS-003'))

    def test_full_profile_and_missing_step(self):
        with tempfile.TemporaryDirectory() as directory:
            wizard = Wizard(directory)
            with self.assertRaisesRegex(ValueError, 'Faltan capturas'):
                wizard.finish(dict(device_id='SALUS-003'))
            wizard.captures = {p: fixture(p) for p in POSES}
            wizard.captures['stationary'] = fixture('z+')
            wizard.finish(dict(device_id='SALUS-003'))
            result = load_json(wizard.snapshot()['profile'])
            self.assertIsNotNone(result['gyro'])
            self.assertIsNotNone(result['accel'])

    def test_failure_retains_previous_good_step(self):
        with tempfile.TemporaryDirectory() as directory:
            wizard = Wizard(directory)
            wizard.update(steps={'z+': {'path': 'previous.json'}}, busy=True)
            class Link:
                def __enter__(self): return self
                def __exit__(self, *_): pass
            wizard.serial_factory = lambda *a, **k: Link()
            with patch('imu_calibration_app.capture', side_effect=TimeoutError('No diagnostic response')):
                wizard.run('capture', dict(port='/dev/test', pose='z+', warmup=0, device_id='SALUS-003'))
            state = wizard.snapshot()
            self.assertFalse(state['busy'])
            self.assertIn('no respondió', state['error']['message'])
            self.assertIn('z+', state['steps'])

    def test_busy_and_cancel_do_not_start_second_reader(self):
        wizard = Wizard('/tmp/unused')
        wizard.update(busy=True)
        with self.assertRaisesRegex(ValueError, 'curso'):
            wizard.start('preview', dict(port='/dev/test', device_id='SALUS-003'))
        wizard.cancel.set()
        with self.assertRaisesRegex(ValueError, 'Cancelled'):
            wizard.sleep(0)

    def test_http_page_and_token_gate(self):
        with tempfile.TemporaryDirectory() as directory:
            server = Server(('127.0.0.1', 0), Handler)
            server.wizard = Wizard(directory)
            server.token = 'test-token'
            worker = threading.Thread(target=server.serve_forever, daemon=True)
            worker.start()
            url = f'http://127.0.0.1:{server.server_port}'
            try:
                with urlopen(url) as response:
                    html = response.read().decode()
                self.assertIn("const token='test-token'", html)
                self.assertNotIn('__DEFAULT_PORT__', html)
                request = Request(url+'/api/start', data=b'{}', headers={'Content-Type': 'application/json'})
                with self.assertRaises(HTTPError) as error:
                    urlopen(request)
                self.assertEqual(error.exception.code, 403)
                request = Request(url+'/api/status', headers={'X-Salus-Token': 'test-token'})
                with urlopen(request) as response:
                    self.assertFalse(json.load(response)['busy'])
            finally:
                server.shutdown()
                server.server_close()
                worker.join()


if __name__ == '__main__':
    unittest.main()

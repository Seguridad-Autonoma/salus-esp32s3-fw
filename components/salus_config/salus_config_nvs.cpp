#include "salus_config_nvs.hpp"
#include "nvs.h"
#include "nvs_flash.h"
namespace salus {
esp_err_t loadConfig(ControlConfig &out) {
  out = defaultConfig();
  auto e = nvs_flash_init();
  if (e != ESP_OK)
    return e; // Never erase on init failure.
  nvs_handle_t h;
  e = nvs_open("salus_v3", NVS_READONLY, &h);
  if (e != ESP_OK)
    return e;
  unsigned char record[configRecordSize];
  size_t n = sizeof(record);
  e = nvs_get_blob(h, "control_v1", record, &n);
  nvs_close(h);
  if (e != ESP_OK)
    return e;
  return decodeConfig(record, n, out) ? ESP_OK : ESP_ERR_INVALID_CRC;
}
esp_err_t saveConfig(const ControlConfig &c) {
  unsigned char record[configRecordSize];
  if (!encodeConfig(c, record, sizeof(record)))
    return ESP_ERR_INVALID_ARG;
  nvs_handle_t h;
  auto e = nvs_open("salus_v3", NVS_READWRITE, &h);
  if (e != ESP_OK)
    return e;
  e = nvs_set_blob(h, "control_v1", record, sizeof(record));
  if (e == ESP_OK)
    e = nvs_commit(h);
  nvs_close(h);
  return e;
}
} // namespace salus

#include "nvs.h"
#include "salus_config_nvs.hpp"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <vector>
static int initialization_error = 0, commit_error = 0, writes = 0;
static std::vector<unsigned char> stored, pending;
esp_err_t nvs_flash_init() { return initialization_error; }
esp_err_t nvs_open(const char *name, int, nvs_handle_t *h) {
  assert(strcmp(name, "salus_v3") == 0);
  *h = 1;
  return 0;
}
void nvs_close(nvs_handle_t) {}
esp_err_t nvs_get_blob(nvs_handle_t, const char *key, void *out, size_t *n) {
  assert(strcmp(key, "control_v1") == 0);
  if (stored.empty())
    return ESP_ERR_NVS_NOT_FOUND;
  if (*n < stored.size())
    return ESP_FAIL;
  *n = stored.size();
  memcpy(out, stored.data(), *n);
  return 0;
}
esp_err_t nvs_set_blob(nvs_handle_t, const char *, const void *data, size_t n) {
  ++writes;
  const auto *bytes = static_cast<const unsigned char *>(data);
  pending.assign(bytes, bytes + n);
  return 0;
}
esp_err_t nvs_commit(nvs_handle_t) {
  if (commit_error)
    return commit_error;
  stored = pending;
  return 0;
}
int main() {
  using namespace salus;
  ControlConfig c;
  assert(loadConfig(c) == ESP_ERR_NVS_NOT_FOUND &&
         c.speed.maxSpeedMps == 4.17f && writes == 0);
  c.speed.maxSpeedMps = 2;
  assert(saveConfig(c) == ESP_OK && writes == 1);
  ControlConfig read;
  assert(loadConfig(read) == ESP_OK && read.speed.maxSpeedMps == 2 &&
         writes == 1);
  commit_error = 17;
  c.speed.maxSpeedMps = 3;
  assert(saveConfig(c) == 17);
  assert(loadConfig(read) == ESP_OK && read.speed.maxSpeedMps == 2);
  commit_error = 0;
  stored.back() ^= 1;
  assert(loadConfig(read) == ESP_ERR_INVALID_CRC &&
         read.speed.maxSpeedMps == 4.17f);
  initialization_error = 23;
  assert(loadConfig(read) == 23 && read.speed.maxSpeedMps == 4.17f);
  puts("NVS: absent, valid, failed commit, corrupt and initialization failure "
       "passed");
}

#include "grundfos_listener.h"

#include <algorithm>

#include "esphome/core/log.h"

namespace esphome::grundfos_ble {

ESPHOME_LOG_TAG(TAG, "grundfos_ble");

static constexpr auto GRUNDFOS_UUID = ble_device_base::ESPBTUUID::from_uint16(0xFE5D);
static constexpr size_t MAX_SERVICE_DATA_LOG = 16;

bool GrundfosListener::parse_device(const ble_device_base::ESPBTDevice &device) {
  const auto *data = ble_device_base::find_adv_data(device.get_service_datas(), GRUNDFOS_UUID);
  if (data == nullptr)
    return false;
  // A packet can come without the scan response that holds the name; the next one has it
  const StringRef name = device.get_name();
  if (name.empty())
    return true;
  const uint64_t address = device.address_uint64();
  if (this->logged_.size() == MAX_DEVICES ||
      std::find(this->logged_.begin(), this->logged_.end(), address) != this->logged_.end())
    return true;
  this->logged_.push_back(address);
  char addr_buf[MAC_ADDRESS_PRETTY_BUFFER_SIZE];
  // The RSSI tells two pumps of the same model apart: the nearer one is stronger
  ESP_LOGI(TAG, "Found Grundfos device '%.*s' (MAC: %s, RSSI: %d dB)", static_cast<int>(name.size()), name.c_str(),
           device.address_str_to(addr_buf), device.get_rssi());
#if ESPHOME_LOG_LEVEL >= ESPHOME_LOG_LEVEL_DEBUG
  char hex_buf[format_hex_pretty_size(MAX_SERVICE_DATA_LOG)];
  ESP_LOGD(TAG, "  Service data: %s",
           format_hex_pretty_to(hex_buf, data->data(), std::min(data->size(), MAX_SERVICE_DATA_LOG)));
#endif
  return true;
}

}  // namespace esphome::grundfos_ble

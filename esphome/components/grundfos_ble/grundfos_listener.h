#pragma once

#include <cstddef>
#include <cstdint>

#include "esphome/components/ble_device_base/ble_device.h"
#include "esphome/core/helpers.h"

namespace esphome::grundfos_ble {

/// Logs each Grundfos device in range once, with its name and MAC address, so that the address for a ble_client can
/// be found without an app. A Grundfos device sends service data with the 16-bit UUID 0xFE5D, which the Bluetooth SIG
/// assigned to Grundfos.
class GrundfosListener : public ble_device_base::ESPBTDeviceListener {
 public:
  bool parse_device(const ble_device_base::ESPBTDevice &device) override;

 protected:
  /// Devices logged since boot. A pump advertises several times per second; each device is logged once.
  static constexpr size_t MAX_DEVICES = 8;
  StaticVector<uint64_t, MAX_DEVICES> logged_;
};

}  // namespace esphome::grundfos_ble

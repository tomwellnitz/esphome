#include <gtest/gtest.h>

#include <cstring>
#include <vector>

#include "esphome/components/grundfos_ble/grundfos_listener.h"

namespace esphome::grundfos_ble::testing {

using ble_device_base::ESPBTDevice;

class TestListener : public GrundfosListener {
 public:
  size_t logged() const { return this->logged_.size(); }
};

constexpr uint8_t AD_COMPLETE_NAME = 0x09;
constexpr uint8_t AD_SERVICE_DATA_16 = 0x16;

// The layout a real ALPHA3 advertises: its name and 10 bytes of service data with the UUID 0xFE5D. The data bytes
// here are made up.
std::vector<uint8_t> advertisement(const char *name, uint16_t uuid) {
  std::vector<uint8_t> adv;
  if (name != nullptr) {
    const size_t len = strlen(name);
    adv.push_back(static_cast<uint8_t>(len + 1));
    adv.push_back(AD_COMPLETE_NAME);
    adv.insert(adv.end(), name, name + len);
  }
  adv.insert(adv.end(), {11, AD_SERVICE_DATA_16, static_cast<uint8_t>(uuid & 0xFF), static_cast<uint8_t>(uuid >> 8)});
  adv.insert(adv.end(), 8, 0x00);
  adv.insert(adv.end(), {0x01, 0x02});
  return adv;
}

ESPBTDevice device(const std::vector<uint8_t> &adv, uint8_t last_mac_byte = 0x81) {
  const uint8_t mac[6] = {0xF0, 0x5E, 0xCD, 0xFA, 0xB6, last_mac_byte};
  ESPBTDevice result;
  result.from_scan_result(mac, -59, 0, adv.data(), static_cast<uint16_t>(adv.size()));
  return result;
}

TEST(GrundfosListener, LogsAGrundfosDeviceOnce) {
  TestListener listener;
  const auto adv = advertisement("ALPHA3 25-60 180", 0xFE5D);
  EXPECT_TRUE(listener.parse_device(device(adv)));
  EXPECT_TRUE(listener.parse_device(device(adv)));
  EXPECT_EQ(listener.logged(), 1u);
}

TEST(GrundfosListener, IgnoresOtherServiceData) {
  TestListener listener;
  EXPECT_FALSE(listener.parse_device(device(advertisement("ALPHA3 25-60 180", 0xFE5C))));
  EXPECT_EQ(listener.logged(), 0u);
}

TEST(GrundfosListener, WaitsForAPacketWithTheName) {
  TestListener listener;
  EXPECT_TRUE(listener.parse_device(device(advertisement(nullptr, 0xFE5D))));
  EXPECT_EQ(listener.logged(), 0u);
  EXPECT_TRUE(listener.parse_device(device(advertisement("ALPHA3 25-60 180", 0xFE5D))));
  EXPECT_EQ(listener.logged(), 1u);
}

TEST(GrundfosListener, LogsEachDeviceUpToTheLimit) {
  TestListener listener;
  for (uint8_t i = 0; i < 10; i++)
    listener.parse_device(device(advertisement("ALPHA2", 0xFE5D), i));
  EXPECT_EQ(listener.logged(), 8u);
}

}  // namespace esphome::grundfos_ble::testing

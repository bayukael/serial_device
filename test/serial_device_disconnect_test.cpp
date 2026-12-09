// Intended behavior for disconnect():
//
//   - always returns true;
//   - is idempotent;
//   - always returns the device to CLOSED, regardless of the prior state
//     (CLOSED, OPEN, or DISCONNECTED).
//
// See docs/intended_behavior.md.

#include "pty_pair.h"

#include <gtest/gtest.h>
#include <serial_device/SerialDevice.h>

using namespace pendarlab::lib::comm::transport;
using serial_device_test::PtyPair;
using serial_device_test::readWithRetry;

namespace
{
  void configureValid(SerialDevice& device)
  {
    device.setBaudRate(SerialDevice::BaudRate::B_115200);
    device.setReadConfig(0, 10);
  }

  void bringToDisconnected(SerialDevice& device, PtyPair& pair)
  {
    configureValid(device);
    ASSERT_EQ(device.connect(pair.slavePath(), SerialDevice::RWMode::BOTH), true);
    pair.hangup();
    uint8_t buffer = 0;
    ASSERT_EQ(readWithRetry(device, &buffer, 1), -1);
    ASSERT_EQ(device.status(), SerialDevice::State::DISCONNECTED);
  }
} // namespace

TEST(DisconnectTest, DisconnectFromClosedReturnsTrueAndStaysClosed)
{
  SerialDevice device;

  EXPECT_EQ(device.status(), SerialDevice::State::CLOSED);
  EXPECT_EQ(device.disconnect(), true);
  EXPECT_EQ(device.status(), SerialDevice::State::CLOSED);
}

TEST(DisconnectTest, DisconnectFromOpenReturnsTrueAndCloses)
{
  PtyPair pair;
  SerialDevice device;
  configureValid(device);
  ASSERT_EQ(device.connect(pair.slavePath(), SerialDevice::RWMode::BOTH), true);

  EXPECT_EQ(device.disconnect(), true);
  EXPECT_EQ(device.status(), SerialDevice::State::CLOSED);
}

TEST(DisconnectTest, DisconnectIsIdempotent)
{
  PtyPair pair;
  SerialDevice device;
  configureValid(device);
  ASSERT_EQ(device.connect(pair.slavePath(), SerialDevice::RWMode::BOTH), true);

  EXPECT_EQ(device.disconnect(), true);
  EXPECT_EQ(device.status(), SerialDevice::State::CLOSED);
  EXPECT_EQ(device.disconnect(), true);
  EXPECT_EQ(device.status(), SerialDevice::State::CLOSED);
  EXPECT_EQ(device.disconnect(), true);
  EXPECT_EQ(device.status(), SerialDevice::State::CLOSED);
}

TEST(DisconnectTest, DisconnectFromDisconnectedReturnsTrueAndReturnsToClosed)
{
  PtyPair pair;
  SerialDevice device;
  bringToDisconnected(device, pair);

  EXPECT_EQ(device.disconnect(), true);
  EXPECT_EQ(device.status(), SerialDevice::State::CLOSED);
}

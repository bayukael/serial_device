// Intended hangup detection:
//
//   The user can detect a remote hangup (DISCONNECTED state) by calling
//   readData() or writeData(). When a remote hangup is detected the state
//   becomes DISCONNECTED, and subsequent readData()/writeData() calls return -1
//   without operating on the file descriptor. The user can call disconnect() to
//   return to CLOSED.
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

  void connectDevice(SerialDevice& device, PtyPair& pair)
  {
    configureValid(device);
    ASSERT_EQ(device.connect(pair.slavePath(), SerialDevice::RWMode::BOTH), true);
  }
} // namespace

TEST(HangupTest, ReadDetectsHangupAndMarksDisconnected)
{
  PtyPair pair;
  SerialDevice device;
  connectDevice(device, pair);

  pair.hangup();

  uint8_t buffer = 0;
  EXPECT_EQ(readWithRetry(device, &buffer, 1), -1);
  EXPECT_EQ(device.status(), SerialDevice::State::DISCONNECTED);

  // Subsequent reads keep returning -1 and do not resurrect the connection.
  EXPECT_EQ(device.readData(&buffer, 1), -1);
  EXPECT_EQ(device.status(), SerialDevice::State::DISCONNECTED);
}

TEST(HangupTest, WriteDetectsHangupAndMarksDisconnected)
{
  PtyPair pair;
  SerialDevice device;
  connectDevice(device, pair);

  pair.hangup();

  const uint8_t payload = 0x55;
  EXPECT_EQ(device.writeData(&payload, 1), -1);
  EXPECT_EQ(device.status(), SerialDevice::State::DISCONNECTED);

  // Subsequent writes keep returning -1 without touching the descriptor.
  EXPECT_EQ(device.writeData(&payload, 1), -1);
  EXPECT_EQ(device.status(), SerialDevice::State::DISCONNECTED);
}

TEST(HangupTest, DisconnectAfterDetectedHangupReturnsToClosed)
{
  PtyPair pair;
  SerialDevice device;
  connectDevice(device, pair);

  pair.hangup();
  uint8_t buffer = 0;
  ASSERT_EQ(readWithRetry(device, &buffer, 1), -1);
  ASSERT_EQ(device.status(), SerialDevice::State::DISCONNECTED);

  EXPECT_EQ(device.disconnect(), true);
  EXPECT_EQ(device.status(), SerialDevice::State::CLOSED);
}

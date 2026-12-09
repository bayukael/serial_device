// Intended state machine:
//
//   OPEN         - the device is connected through connect()
//   DISCONNECTED - the device was hung up by the remote
//   CLOSED       - the device is not connected, OR was disconnected through
//                  disconnect(), OR after a failed connect()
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
} // namespace

TEST(StateMachineTest, InitialStateIsClosed)
{
  SerialDevice device;
  EXPECT_EQ(device.status(), SerialDevice::State::CLOSED);
}

TEST(StateMachineTest, SuccessfulConnectMovesToOpen)
{
  PtyPair pair;
  SerialDevice device;
  configureValid(device);

  ASSERT_EQ(device.connect(pair.slavePath(), SerialDevice::RWMode::BOTH), true);
  EXPECT_EQ(device.status(), SerialDevice::State::OPEN);
}

TEST(StateMachineTest, DisconnectMovesToClosed)
{
  PtyPair pair;
  SerialDevice device;
  configureValid(device);
  ASSERT_EQ(device.connect(pair.slavePath(), SerialDevice::RWMode::BOTH), true);

  ASSERT_EQ(device.disconnect(), true);
  EXPECT_EQ(device.status(), SerialDevice::State::CLOSED);
}

TEST(StateMachineTest, FailedConnectLeavesClosed)
{
  SerialDevice device;
  configureValid(device);

  ASSERT_EQ(device.connect("/dev/null", SerialDevice::RWMode::BOTH), false);
  EXPECT_EQ(device.status(), SerialDevice::State::CLOSED);
}

TEST(StateMachineTest, RemoteHangupDetectedByReadMovesToDisconnected)
{
  PtyPair pair;
  SerialDevice device;
  configureValid(device);
  ASSERT_EQ(device.connect(pair.slavePath(), SerialDevice::RWMode::BOTH), true);

  pair.hangup();
  uint8_t buffer = 0;
  ASSERT_EQ(readWithRetry(device, &buffer, 1), -1);
  EXPECT_EQ(device.status(), SerialDevice::State::DISCONNECTED);
}

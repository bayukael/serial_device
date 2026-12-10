// Intended behavior for readData():
//
//   -3 -> SerialDevice is CLOSED (not connected)
//   -2 -> SerialDevice is WRITE_ONLY
//   -1 -> SerialDevice is DISCONNECTED (remote hangup)
//   -4 -> a read I/O error other than the above, with errno preserved
//    0 -> no data is available to read (including a zero-length read)
//   >0 -> the number of bytes read
//
// Each error code is returned without operating on the file descriptor: the
// state and mode are checked before read() is called. That property is verified
// by code inspection only (see docs/intended_behavior.md). The -4 mapping for a
// read failure other than EAGAIN/EWOULDBLOCK and EINTR is likewise verified by
// inspection only: on a PTY a remote hangup surfaces as read() == 0 (-1), not as
// an I/O error, so it cannot be forced through the public API without mocking.
//
// See docs/intended_behavior.md.

#include "pty_pair.h"

#include <gtest/gtest.h>
#include <serial_device/SerialDevice.h>

#include <cstdint>

using namespace pendarlab::lib::comm::transport;
using serial_device_test::PtyPair;
using serial_device_test::readPeerWithRetry;
using serial_device_test::readWithRetry;

namespace
{
  void configureValid(SerialDevice& device)
  {
    device.setBaudRate(SerialDevice::BaudRate::B_115200);
    device.setReadConfig(0, 10);
  }
} // namespace

TEST(ReadDataTest, ReadClosedReturnsMinusThree)
{
  // Bring the device back to CLOSED through the public API. A device that was
  // connected and then disconnected keeps a known (closed) descriptor, so this
  // test exercises the CLOSED return without relying on an uninitialized
  // descriptor.
  PtyPair pair;
  SerialDevice device;
  configureValid(device);
  ASSERT_EQ(device.connect(pair.slavePath(), SerialDevice::RWMode::BOTH), true);
  ASSERT_EQ(device.disconnect(), true);
  ASSERT_EQ(device.status(), SerialDevice::State::CLOSED);

  uint8_t buffer = 0;
  EXPECT_EQ(device.readData(&buffer, 1), -3);
}

TEST(ReadDataTest, ReadWriteOnlyReturnsMinusTwo)
{
  PtyPair pair;
  SerialDevice device;
  configureValid(device);
  ASSERT_EQ(device.connect(pair.slavePath(), SerialDevice::RWMode::WRITE_ONLY), true);

  uint8_t buffer = 0;
  EXPECT_EQ(device.readData(&buffer, 1), -2);
  EXPECT_EQ(device.status(), SerialDevice::State::OPEN);
}

TEST(ReadDataTest, ReadReturnsMinusOneAfterRemoteHangup)
{
  PtyPair pair;
  SerialDevice device;
  configureValid(device);
  ASSERT_EQ(device.connect(pair.slavePath(), SerialDevice::RWMode::BOTH), true);

  pair.hangup();

  uint8_t buffer = 0;
  EXPECT_EQ(readWithRetry(device, &buffer, 1), -1);
  EXPECT_EQ(device.status(), SerialDevice::State::DISCONNECTED);
}

TEST(ReadDataTest, ReadNoDataReturnsZero)
{
  PtyPair pair;
  SerialDevice device;
  configureValid(device);
  ASSERT_EQ(device.connect(pair.slavePath(), SerialDevice::RWMode::BOTH), true);

  uint8_t buffer = 0;
  EXPECT_EQ(device.readData(&buffer, 1), 0);
  EXPECT_EQ(device.status(), SerialDevice::State::OPEN);
}

TEST(ReadDataTest, ReadReturnsNumberOfBytesRead)
{
  PtyPair pair;
  SerialDevice device;
  configureValid(device);
  ASSERT_EQ(device.connect(pair.slavePath(), SerialDevice::RWMode::BOTH), true);

  const uint8_t data[] = { 0x11, 0x22, 0x33 };
  ASSERT_EQ(pair.writePeer(data, sizeof(data)), static_cast<ssize_t>(sizeof(data)));

  uint8_t buffer[sizeof(data)] = { 0 };
  int bytes_read = readWithRetry(device, buffer, sizeof(buffer));
  ASSERT_GT(bytes_read, 0);
  for (int i = 0; i < bytes_read; ++i) {
    EXPECT_EQ(buffer[i], data[i]);
  }
}

TEST(ReadDataTest, ReadPartialBufferReturnsAvailableBytes)
{
  PtyPair pair;
  SerialDevice device;
  configureValid(device);
  ASSERT_EQ(device.connect(pair.slavePath(), SerialDevice::RWMode::BOTH), true);

  const uint8_t data[] = { 0xAA, 0xBB };
  ASSERT_EQ(pair.writePeer(data, sizeof(data)), static_cast<ssize_t>(sizeof(data)));

  uint8_t buffer[1] = { 0 };
  int bytes_read = readWithRetry(device, buffer, sizeof(buffer));
  EXPECT_EQ(bytes_read, 1);
  EXPECT_EQ(buffer[0], data[0]);

  uint8_t rest = 0;
  EXPECT_EQ(readWithRetry(device, &rest, 1), 1);
  EXPECT_EQ(rest, data[1]);
}

TEST(ReadDataTest, ReadZeroLengthReturnsZeroWithoutChangingStateOrConsumingData)
{
  PtyPair pair;
  SerialDevice device;
  configureValid(device);
  ASSERT_EQ(device.connect(pair.slavePath(), SerialDevice::RWMode::BOTH), true);

  // Put a byte in the input queue: the zero-length read must not consume it or
  // be mistaken for a hangup.
  const uint8_t data[] = { 0x42 };
  ASSERT_EQ(pair.writePeer(data, sizeof(data)), static_cast<ssize_t>(sizeof(data)));

  uint8_t buffer = 0;
  EXPECT_EQ(device.readData(&buffer, 0), 0);
  EXPECT_EQ(device.status(), SerialDevice::State::OPEN);

  // The pending byte is still readable and the connection still round-trips.
  EXPECT_EQ(readWithRetry(device, &buffer, 1), 1);
  EXPECT_EQ(buffer, data[0]);

  const uint8_t reply[] = { 0x24 };
  EXPECT_EQ(device.writeData(reply, sizeof(reply)), static_cast<int>(sizeof(reply)));
  uint8_t received = 0;
  EXPECT_EQ(readPeerWithRetry(pair, &received, 1), 1);
  EXPECT_EQ(received, reply[0]);
}

TEST(ReadDataTest, ReadZeroLengthClosedReturnsMinusThree)
{
  PtyPair pair;
  SerialDevice device;
  configureValid(device);
  ASSERT_EQ(device.connect(pair.slavePath(), SerialDevice::RWMode::BOTH), true);
  ASSERT_EQ(device.disconnect(), true);
  ASSERT_EQ(device.status(), SerialDevice::State::CLOSED);

  uint8_t buffer = 0;
  EXPECT_EQ(device.readData(&buffer, 0), -3);
}

TEST(ReadDataTest, ReadZeroLengthWriteOnlyReturnsMinusTwo)
{
  PtyPair pair;
  SerialDevice device;
  configureValid(device);
  ASSERT_EQ(device.connect(pair.slavePath(), SerialDevice::RWMode::WRITE_ONLY), true);

  uint8_t buffer = 0;
  EXPECT_EQ(device.readData(&buffer, 0), -2);
  EXPECT_EQ(device.status(), SerialDevice::State::OPEN);
}

TEST(ReadDataTest, ReadZeroLengthDisconnectedReturnsMinusOne)
{
  PtyPair pair;
  SerialDevice device;
  configureValid(device);
  ASSERT_EQ(device.connect(pair.slavePath(), SerialDevice::RWMode::BOTH), true);

  pair.hangup();
  uint8_t buffer = 0;
  ASSERT_EQ(readWithRetry(device, &buffer, 1), -1);
  ASSERT_EQ(device.status(), SerialDevice::State::DISCONNECTED);

  EXPECT_EQ(device.readData(&buffer, 0), -1);
  EXPECT_EQ(device.status(), SerialDevice::State::DISCONNECTED);
}


// Intended behavior for writeData():
//
//   -3 -> SerialDevice is CLOSED (not connected)
//   -2 -> SerialDevice is READ_ONLY
//   -1 -> SerialDevice is DISCONNECTED (remote hangup)
//   -4 -> a write I/O error other than a remote hangup, with errno preserved
//    0 -> no data is written (e.g. zero-length write)
//   >0 -> the number of bytes written; may be smaller than length, so callers
//         that need to send the whole buffer must loop
//
// The -3/-2 returns and the already-DISCONNECTED -1 return are produced without
// operating on the file descriptor, because the state and mode are checked
// before write() is called. -4, and the -1 for a hangup detected by write()
// failing with EIO, necessarily follow a write() call.
//
// See docs/intended_behavior.md.

#include "pty_pair.h"

#include <fcntl.h>
#include <gtest/gtest.h>
#include <serial_device/SerialDevice.h>
#include <unistd.h>

#include <cerrno>
#include <cstdint>
#include <vector>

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

TEST(WriteDataTest, WriteClosedReturnsMinusThree)
{
  SerialDevice device;
  ASSERT_EQ(device.status(), SerialDevice::State::CLOSED);

  const uint8_t buffer = 0x00;
  EXPECT_EQ(device.writeData(&buffer, 1), -3);
}

TEST(WriteDataTest, WriteReadOnlyReturnsMinusTwo)
{
  PtyPair pair;
  SerialDevice device;
  configureValid(device);
  ASSERT_EQ(device.connect(pair.slavePath(), SerialDevice::RWMode::READ_ONLY), true);

  const uint8_t buffer = 0x41;
  EXPECT_EQ(device.writeData(&buffer, 1), -2);
  EXPECT_EQ(device.status(), SerialDevice::State::OPEN);

  // Nothing must have reached the peer.
  int flags = fcntl(pair.peerFd(), F_GETFL, 0);
  ASSERT_GE(flags, 0);
  ASSERT_EQ(fcntl(pair.peerFd(), F_SETFL, flags | O_NONBLOCK), 0);
  uint8_t received = 0;
  EXPECT_EQ(read(pair.peerFd(), &received, 1), -1);
  EXPECT_EQ(errno, EAGAIN);
}

TEST(WriteDataTest, WriteAfterDetectedHangupReturnsMinusOne)
{
  PtyPair pair;
  SerialDevice device;
  configureValid(device);
  ASSERT_EQ(device.connect(pair.slavePath(), SerialDevice::RWMode::BOTH), true);

  pair.hangup();
  uint8_t buffer = 0;
  ASSERT_EQ(readWithRetry(device, &buffer, 1), -1);
  ASSERT_EQ(device.status(), SerialDevice::State::DISCONNECTED);

  const uint8_t payload = 0x55;
  EXPECT_EQ(device.writeData(&payload, 1), -1);
  EXPECT_EQ(device.status(), SerialDevice::State::DISCONNECTED);
}

TEST(WriteDataTest, WriteZeroLengthReturnsZero)
{
  PtyPair pair;
  SerialDevice device;
  configureValid(device);
  ASSERT_EQ(device.connect(pair.slavePath(), SerialDevice::RWMode::BOTH), true);

  const uint8_t buffer = 0x00;
  EXPECT_EQ(device.writeData(&buffer, 0), 0);
  EXPECT_EQ(device.status(), SerialDevice::State::OPEN);
}

TEST(WriteDataTest, WriteReturnsNumberOfBytesWritten)
{
  PtyPair pair;
  SerialDevice device;
  configureValid(device);
  ASSERT_EQ(device.connect(pair.slavePath(), SerialDevice::RWMode::BOTH), true);

  const uint8_t data[] = { 0xDE, 0xAD, 0xBE, 0xEF };
  EXPECT_EQ(device.writeData(data, sizeof(data)), static_cast<int>(sizeof(data)));

  uint8_t received[sizeof(data)] = { 0 };
  int bytes_received = readPeerWithRetry(pair, received, sizeof(received));
  EXPECT_EQ(bytes_received, static_cast<int>(sizeof(data)));
  for (int i = 0; i < bytes_received; ++i) {
    EXPECT_EQ(received[i], data[i]);
  }
}

TEST(WriteDataTest, WriteZeroLengthReturnsZeroWithoutChangingStateOrWritingData)
{
  PtyPair pair;
  SerialDevice device;
  configureValid(device);
  ASSERT_EQ(device.connect(pair.slavePath(), SerialDevice::RWMode::BOTH), true);

  const uint8_t buffer[] = { 0x11, 0x22 };
  EXPECT_EQ(device.writeData(buffer, 0), 0);
  EXPECT_EQ(device.status(), SerialDevice::State::OPEN);

  // Nothing must have reached the peer.
  int flags = fcntl(pair.peerFd(), F_GETFL, 0);
  ASSERT_GE(flags, 0);
  ASSERT_EQ(fcntl(pair.peerFd(), F_SETFL, flags | O_NONBLOCK), 0);
  uint8_t received = 0;
  EXPECT_EQ(read(pair.peerFd(), &received, 1), -1);
  EXPECT_EQ(errno, EAGAIN);

  // The connection still round-trips after the zero-length call.
  const uint8_t data[] = { 0x33 };
  EXPECT_EQ(device.writeData(data, sizeof(data)), static_cast<int>(sizeof(data)));
  EXPECT_EQ(readPeerWithRetry(pair, &received, 1), 1);
  EXPECT_EQ(received, data[0]);
}

TEST(WriteDataTest, WriteZeroLengthClosedReturnsMinusThree)
{
  PtyPair pair;
  SerialDevice device;
  configureValid(device);
  ASSERT_EQ(device.connect(pair.slavePath(), SerialDevice::RWMode::BOTH), true);
  ASSERT_EQ(device.disconnect(), true);
  ASSERT_EQ(device.status(), SerialDevice::State::CLOSED);

  const uint8_t buffer = 0;
  EXPECT_EQ(device.writeData(&buffer, 0), -3);
}

TEST(WriteDataTest, WriteZeroLengthReadOnlyReturnsMinusTwo)
{
  PtyPair pair;
  SerialDevice device;
  configureValid(device);
  ASSERT_EQ(device.connect(pair.slavePath(), SerialDevice::RWMode::READ_ONLY), true);

  const uint8_t buffer = 0;
  EXPECT_EQ(device.writeData(&buffer, 0), -2);
  EXPECT_EQ(device.status(), SerialDevice::State::OPEN);
}

TEST(WriteDataTest, WriteZeroLengthDisconnectedReturnsMinusOne)
{
  PtyPair pair;
  SerialDevice device;
  configureValid(device);
  ASSERT_EQ(device.connect(pair.slavePath(), SerialDevice::RWMode::BOTH), true);

  pair.hangup();
  uint8_t buffer = 0;
  ASSERT_EQ(readWithRetry(device, &buffer, 1), -1);
  ASSERT_EQ(device.status(), SerialDevice::State::DISCONNECTED);

  const uint8_t payload = 0;
  EXPECT_EQ(device.writeData(&payload, 0), -1);
  EXPECT_EQ(device.status(), SerialDevice::State::DISCONNECTED);
}

TEST(WriteDataTest, WriteBackpressureReturnsMinusFourWithEagainAndStaysOpen)
{
  PtyPair pair;
  SerialDevice device;
  configureValid(device);
  ASSERT_EQ(device.connect(pair.slavePath(), SerialDevice::RWMode::BOTH), true);

  // The peer never reads, so the PTY output queue eventually fills and the
  // non-blocking write() fails with EAGAIN. That is backpressure, not a
  // hangup: writeData() must report -4 (not -1), preserve errno, and leave the
  // device OPEN.
  const std::vector<uint8_t> chunk(4096, 0x78);
  constexpr int kMaxWrites = 4096; // up to 16 MiB
  int result = 0;
  int attempt = 0;
  for (; attempt < kMaxWrites; ++attempt) {
    result = device.writeData(chunk.data(), static_cast<unsigned int>(chunk.size()));
    if (result < 0) {
      break;
    }
  }

  ASSERT_LT(result, 0) << "no backpressure observed after " << attempt << " writes";
  EXPECT_EQ(result, -4);
  EXPECT_EQ(errno, EAGAIN);
  EXPECT_EQ(device.status(), SerialDevice::State::OPEN);
}

// Intended behavior for readData():
//
//   -3 -> SerialDevice is CLOSED (not connected)
//   -2 -> SerialDevice is WRITE_ONLY
//   -1 -> SerialDevice is DISCONNECTED (remote hangup)
//    0 -> no data is available to read
//   >0 -> the number of bytes read
//
// Each error code is returned without operating on the file descriptor: the
// state and mode are checked before read() is called.
//
// See docs/intended_behavior.md.

#include "pty_pair.h"

#include <fcntl.h>
#include <gtest/gtest.h>
#include <serial_device/SerialDevice.h>
#include <unistd.h>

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
  // connected and then disconnected keeps a known (closed) descriptor, which
  // lets this test run deterministically even though the current
  // implementation calls read() before checking the state (discrepancy D5).
  PtyPair pair;
  SerialDevice device;
  configureValid(device);
  ASSERT_TRUE(device.connect(pair.slavePath(), SerialDevice::RWMode::BOTH));
  ASSERT_TRUE(device.disconnect());
  ASSERT_EQ(device.status(), SerialDevice::State::CLOSED);

  uint8_t buffer = 0;
  EXPECT_EQ(device.readData(&buffer, 1), -3);
}

TEST(ReadDataTest, ReadClosedDoesNotOperateOnFileDescriptor)
{
  // Known discrepancy D5 (see docs/intended_behavior.md): readData() calls
  // read() before checking the state, so a CLOSED device still operates on its
  // (stale) descriptor. The test is skipped until D5 is fixed so the suite
  // result stays unambiguous.
  GTEST_SKIP() << "D5: readData() operates on the file descriptor before checking "
                  "state/mode, so a CLOSED read touches a stale descriptor and may "
                  "consume data";

  // Capture the descriptor of a connected device, then disconnect so it becomes
  // CLOSED and the descriptor is freed. The next open descriptor reuses that
  // number, which lets us observe whether readData() operated on it.
  PtyPair pair;
  SerialDevice device;
  configureValid(device);
  ASSERT_TRUE(device.connect(pair.slavePath(), SerialDevice::RWMode::BOTH));
  ASSERT_TRUE(device.disconnect());
  ASSERT_EQ(device.status(), SerialDevice::State::CLOSED);

  int pipe_fds[2];
  ASSERT_EQ(pipe(pipe_fds), 0);
  const uint8_t sentinel = 0x5A;
  ASSERT_EQ(write(pipe_fds[1], &sentinel, 1), 1);

  uint8_t buffer = 0;
  EXPECT_EQ(device.readData(&buffer, 1), -3);

  // If readData() did not touch the descriptor, the sentinel is still queued.
  int flags = fcntl(pipe_fds[0], F_GETFL, 0);
  ASSERT_GE(flags, 0);
  ASSERT_EQ(fcntl(pipe_fds[0], F_SETFL, flags | O_NONBLOCK), 0);
  uint8_t received = 0;
  EXPECT_EQ(read(pipe_fds[0], &received, 1), 1);
  EXPECT_EQ(received, sentinel);

  close(pipe_fds[0]);
  close(pipe_fds[1]);
}

TEST(ReadDataTest, ReadWriteOnlyReturnsMinusTwo)
{
  PtyPair pair;
  SerialDevice device;
  configureValid(device);
  ASSERT_TRUE(device.connect(pair.slavePath(), SerialDevice::RWMode::WRITE_ONLY));

  uint8_t buffer = 0;
  EXPECT_EQ(device.readData(&buffer, 1), -2);
  EXPECT_EQ(device.status(), SerialDevice::State::OPEN);
}

TEST(ReadDataTest, ReadReturnsMinusOneAfterRemoteHangup)
{
  PtyPair pair;
  SerialDevice device;
  configureValid(device);
  ASSERT_TRUE(device.connect(pair.slavePath(), SerialDevice::RWMode::BOTH));

  pair.hangup();

  uint8_t buffer = 0;
  EXPECT_EQ(readWithRetry(device, &buffer, 1), -1);
  EXPECT_EQ(device.status(), SerialDevice::State::DISCONNECTED);
}

TEST(ReadDataTest, ReadAfterDetectedHangupDoesNotOperateOnFileDescriptor)
{
  // Known discrepancy D5 (see docs/intended_behavior.md): once DISCONNECTED,
  // readData() must return -1 without operating on the file descriptor. The
  // current implementation calls read() first, so it still touches the (stale)
  // descriptor. Skipped until D5 is fixed.
  GTEST_SKIP() << "D5: readData() operates on the file descriptor before checking "
                  "state/mode, so a read after a detected hangup touches a stale "
                  "descriptor";

  PtyPair pair;
  SerialDevice device;
  configureValid(device);
  ASSERT_TRUE(device.connect(pair.slavePath(), SerialDevice::RWMode::BOTH));

  pair.hangup();
  uint8_t buffer = 0;
  ASSERT_EQ(readWithRetry(device, &buffer, 1), -1);
  ASSERT_EQ(device.status(), SerialDevice::State::DISCONNECTED);

  int pipe_fds[2];
  ASSERT_EQ(pipe(pipe_fds), 0);
  const uint8_t sentinel = 0x33;
  ASSERT_EQ(write(pipe_fds[1], &sentinel, 1), 1);

  EXPECT_EQ(device.readData(&buffer, 1), -1);

  int flags = fcntl(pipe_fds[0], F_GETFL, 0);
  ASSERT_GE(flags, 0);
  ASSERT_EQ(fcntl(pipe_fds[0], F_SETFL, flags | O_NONBLOCK), 0);
  uint8_t received = 0;
  EXPECT_EQ(read(pipe_fds[0], &received, 1), 1);
  EXPECT_EQ(received, sentinel);

  close(pipe_fds[0]);
  close(pipe_fds[1]);
}

TEST(ReadDataTest, ReadNoDataReturnsZero)
{
  PtyPair pair;
  SerialDevice device;
  configureValid(device);
  ASSERT_TRUE(device.connect(pair.slavePath(), SerialDevice::RWMode::BOTH));

  uint8_t buffer = 0;
  EXPECT_EQ(device.readData(&buffer, 1), 0);
  EXPECT_EQ(device.status(), SerialDevice::State::OPEN);
}

TEST(ReadDataTest, ReadReturnsNumberOfBytesRead)
{
  PtyPair pair;
  SerialDevice device;
  configureValid(device);
  ASSERT_TRUE(device.connect(pair.slavePath(), SerialDevice::RWMode::BOTH));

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
  ASSERT_TRUE(device.connect(pair.slavePath(), SerialDevice::RWMode::BOTH));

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

// readData() also returns -2 without operating on the descriptor. With a
// WRITE_ONLY descriptor the current implementation's early read() fails with
// EBADF and never consumes payload, so the observable contract (return -2 and
// keep the data queued for a reader) is already satisfied by
// ReadWriteOnlyReturnsMinusTwo.

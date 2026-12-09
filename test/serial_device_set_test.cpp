// Intended behavior for the set*() configuration functions:
//
//   - return true while the device is CLOSED (the setting is stored and applied
//     when connect() is called);
//   - when the device is OPEN, return false if the device is not a terminal
//     device or the setting cannot be applied, and true otherwise.
//
// See docs/intended_behavior.md.

#include "pty_pair.h"

#include <fcntl.h>
#include <gtest/gtest.h>
#include <serial_device/SerialDevice.h>
#include <termios.h>
#include <unistd.h>

using namespace pendarlab::lib::comm::transport;
using serial_device_test::PtyPair;

namespace
{
  void applyAllSettings(SerialDevice& device)
  {
    device.setBaudRate(SerialDevice::BaudRate::B_115200);
    device.setNumOfBitsPerByte(SerialDevice::NumOfBitsPerByte::EIGHT);
    device.setParity(SerialDevice::Parity::NONE);
    device.setStopBits(SerialDevice::StopBits::ONE);
    device.setHardwareFlowControl(false);
    device.setSoftwareFlowControl(false);
    device.setReadConfig(0, 10);
  }

  void openDevice(SerialDevice& device, const PtyPair& pair)
  {
    applyAllSettings(device);
    EXPECT_EQ(device.connect(pair.slavePath(), SerialDevice::RWMode::BOTH), true);
  }

} // namespace

TEST(SetConfigurationTest, AllSettersReturnTrueWhileClosed)
{
  SerialDevice device;

  EXPECT_EQ(device.setBaudRate(SerialDevice::BaudRate::B_115200), true);
  EXPECT_EQ(device.setNumOfBitsPerByte(SerialDevice::NumOfBitsPerByte::EIGHT), true);
  EXPECT_EQ(device.setParity(SerialDevice::Parity::NONE), true);
  EXPECT_EQ(device.setStopBits(SerialDevice::StopBits::ONE), true);
  EXPECT_EQ(device.setHardwareFlowControl(false), true);
  EXPECT_EQ(device.setSoftwareFlowControl(false), true);
  EXPECT_EQ(device.setReadConfig(0, 10), true);

  EXPECT_EQ(device.status(), SerialDevice::State::CLOSED);
}

TEST(SetConfigurationTest, SettersReturnTrueWhileClosedAfterDisconnect)
{
  PtyPair pair;
  SerialDevice device;
  openDevice(device, pair);
  ASSERT_EQ(device.status(), SerialDevice::State::OPEN);
  ASSERT_EQ(device.disconnect(), true);

  EXPECT_EQ(device.setBaudRate(SerialDevice::BaudRate::B_9600), true);
  EXPECT_EQ(device.setNumOfBitsPerByte(SerialDevice::NumOfBitsPerByte::SEVEN), true);
  EXPECT_EQ(device.setParity(SerialDevice::Parity::EVEN), true);
  EXPECT_EQ(device.setStopBits(SerialDevice::StopBits::TWO), true);
  EXPECT_EQ(device.setHardwareFlowControl(true), true);
  EXPECT_EQ(device.setSoftwareFlowControl(true), true);
  EXPECT_EQ(device.setReadConfig(1, 5), true);

  EXPECT_EQ(device.status(), SerialDevice::State::CLOSED);
}

TEST(SetConfigurationTest, SettersReturnTrueOnOpenTerminal)
{
  PtyPair pair;
  SerialDevice device;
  openDevice(device, pair);
  ASSERT_EQ(device.status(), SerialDevice::State::OPEN);

  EXPECT_EQ(device.setBaudRate(SerialDevice::BaudRate::B_9600), true);
  // Keep the character size at EIGHT: a Linux pseudoterminal forces CS8, so
  // requesting a 7-bit size is rejected by tcsetattr() and the setter returns
  // false on a PTY even though the library applies the setting correctly.
  EXPECT_EQ(device.setNumOfBitsPerByte(SerialDevice::NumOfBitsPerByte::EIGHT), true);
  // Keep parity at NONE: a Linux pseudoterminal clears PARENB, so requesting
  // EVEN or ODD is rejected by tcsetattr() and the setter returns false on a
  // PTY even though the library applies the setting correctly.
  EXPECT_EQ(device.setParity(SerialDevice::Parity::NONE), true);
  EXPECT_EQ(device.setStopBits(SerialDevice::StopBits::TWO), true);
  EXPECT_EQ(device.setHardwareFlowControl(true), true);
  EXPECT_EQ(device.setSoftwareFlowControl(true), true);
  EXPECT_EQ(device.setReadConfig(0, 5), true);

  // Applying settings must not change the connection state.
  EXPECT_EQ(device.status(), SerialDevice::State::OPEN);
}

TEST(SetConfigurationTest, SetterReturnsFalseWhenOpenSettingCannotBeApplied)
{
  PtyPair pair;
  SerialDevice device;
  openDevice(device, pair);
  ASSERT_EQ(device.status(), SerialDevice::State::OPEN);

  // B_UNSET is not a valid baud rate, so the setting cannot be applied.
  EXPECT_EQ(device.setBaudRate(SerialDevice::BaudRate::B_UNSET), false);
  EXPECT_EQ(device.status(), SerialDevice::State::OPEN);
}

TEST(SetConfigurationTest, BaudRateAndStopBitsStoredWhileClosedAreAppliedAtConnect)
{
  PtyPair pair;
  SerialDevice device;

  // Store a distinctive configuration while the device is still CLOSED.
  EXPECT_EQ(device.setBaudRate(SerialDevice::BaudRate::B_9600), true);
  EXPECT_EQ(device.setStopBits(SerialDevice::StopBits::TWO), true);
  EXPECT_EQ(device.status(), SerialDevice::State::CLOSED);

  ASSERT_EQ(device.connect(pair.slavePath(), SerialDevice::RWMode::BOTH), true);

  // Inspect the termios state of the slave side to confirm the stored settings
  // were applied by connect().
  int slave_fd = open(pair.slavePath().c_str(), O_RDWR | O_NOCTTY);
  ASSERT_GE(slave_fd, 0);
  termios tty {};
  ASSERT_EQ(tcgetattr(slave_fd, &tty), 0);
  EXPECT_EQ(cfgetospeed(&tty), B9600);
  EXPECT_NE(tty.c_cflag & CSTOPB, 0u);
  close(slave_fd);
}

TEST(SetConfigurationTest, FlowControlAndReadConfigStoredWhileClosedAreAppliedAtConnect)
{
  PtyPair pair;
  SerialDevice device;

  EXPECT_EQ(device.setBaudRate(SerialDevice::BaudRate::B_115200), true);
  EXPECT_EQ(device.setHardwareFlowControl(true), true);
  EXPECT_EQ(device.setSoftwareFlowControl(true), true);
  EXPECT_EQ(device.setReadConfig(4, 7), true);
  EXPECT_EQ(device.status(), SerialDevice::State::CLOSED);

  ASSERT_EQ(device.connect(pair.slavePath(), SerialDevice::RWMode::BOTH), true);

  int slave_fd = open(pair.slavePath().c_str(), O_RDWR | O_NOCTTY);
  ASSERT_GE(slave_fd, 0);
  termios tty {};
  ASSERT_EQ(tcgetattr(slave_fd, &tty), 0);
  EXPECT_NE(tty.c_cflag & CRTSCTS, 0u);
  EXPECT_NE(tty.c_iflag & IXON, 0u);
  EXPECT_NE(tty.c_iflag & IXOFF, 0u);
  EXPECT_EQ(tty.c_cc[VMIN], 4);
  EXPECT_EQ(tty.c_cc[VTIME], 7);
  close(slave_fd);
}

TEST(SetConfigurationTest, NumOfBitsPerByteStoredWhileClosedIsAppliedAtConnect)
{
  // D6 is fixed: configure() clears the CSIZE bits before applying the stored
  // character size. The test is skipped only because Linux pseudoterminals
  // force 8-bit characters (the PTY driver clears CSIZE and sets CS8 after
  // every TCSETS), so a 7-bit setting cannot be read back with tcgetattr()
  // even though the library applies it. The property is verified by code
  // inspection instead.
  GTEST_SKIP() << "Linux pseudoterminals force CS8, so a 7-bit character size "
                  "(D6) cannot be observed";

  PtyPair pair;
  SerialDevice device;
  ASSERT_EQ(device.setBaudRate(SerialDevice::BaudRate::B_115200), true);
  ASSERT_EQ(device.setNumOfBitsPerByte(SerialDevice::NumOfBitsPerByte::SEVEN), true);
  ASSERT_EQ(device.status(), SerialDevice::State::CLOSED);
  ASSERT_EQ(device.connect(pair.slavePath(), SerialDevice::RWMode::BOTH), true);

  int slave_fd = open(pair.slavePath().c_str(), O_RDWR | O_NOCTTY);
  ASSERT_GE(slave_fd, 0);
  termios tty {};
  ASSERT_EQ(tcgetattr(slave_fd, &tty), 0);
  EXPECT_EQ(tty.c_cflag & CSIZE, CS7);
  close(slave_fd);
}

TEST(SetConfigurationTest, ParityStoredWhileClosedIsAppliedAtConnect)
{
  // D7 is fixed: configure() sets PARENB for EVEN and ODD, keeping PARODD clear
  // for EVEN and set for ODD. The test is skipped only because the Linux PTY
  // driver clears PARENB after every TCSETS (pty_set_termios() does
  // `c_cflag &= ~(CSIZE | PARENB)` then `|= CS8 | CREAD`), so PARENB cannot be
  // read back with tcgetattr() even though the library applies it. The property
  // is verified by code inspection instead.
  GTEST_SKIP() << "Linux pseudoterminals clear PARENB, so parity (D7) cannot be "
                  "observed";

  {
    PtyPair pair;
    SerialDevice device;
    ASSERT_EQ(device.setBaudRate(SerialDevice::BaudRate::B_115200), true);
    ASSERT_EQ(device.setParity(SerialDevice::Parity::EVEN), true);
    ASSERT_EQ(device.connect(pair.slavePath(), SerialDevice::RWMode::BOTH), true);

    int slave_fd = open(pair.slavePath().c_str(), O_RDWR | O_NOCTTY);
    ASSERT_GE(slave_fd, 0);
    termios tty {};
    ASSERT_EQ(tcgetattr(slave_fd, &tty), 0);
    EXPECT_NE(tty.c_cflag & PARENB, 0u);
    EXPECT_EQ(tty.c_cflag & PARODD, 0u);
    close(slave_fd);
  }

  {
    PtyPair pair;
    SerialDevice device;
    ASSERT_EQ(device.setBaudRate(SerialDevice::BaudRate::B_115200), true);
    ASSERT_EQ(device.setParity(SerialDevice::Parity::ODD), true);
    ASSERT_EQ(device.connect(pair.slavePath(), SerialDevice::RWMode::BOTH), true);

    int slave_fd = open(pair.slavePath().c_str(), O_RDWR | O_NOCTTY);
    ASSERT_GE(slave_fd, 0);
    termios tty {};
    ASSERT_EQ(tcgetattr(slave_fd, &tty), 0);
    EXPECT_NE(tty.c_cflag & PARENB, 0u);
    EXPECT_NE(tty.c_cflag & PARODD, 0u);
    close(slave_fd);
  }
}

// The intended behavior also returns false from a set*() call when the OPEN
// device is not a terminal device. It is not reachable through the public API:
// connect() only succeeds on a terminal device, so an OPEN SerialDevice is
// always attached to a terminal. This case is therefore covered indirectly by
// the connect() tests that reject non-terminal paths.

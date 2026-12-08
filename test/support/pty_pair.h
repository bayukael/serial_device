#pragma once

#include <serial_device/SerialDevice.h>

#include <cstddef>
#include <cstdint>
#include <string>
#include <sys/types.h>

namespace serial_device_test
{

  /// Owns a pseudoterminal (PTY) pair created by the test itself.
  ///
  /// The master side is kept by this object and represents the "remote" end of
  /// the link. Tests connect a pendarlab::lib::comm::transport::SerialDevice to
  /// slavePath() and can exchange raw bytes with it through readPeer() and
  /// writePeer(). Closing the master side (hangup()) simulates the remote end
  /// going away, which is how a remote hangup is exercised without socat or any
  /// manually pre-created /tmp/ptyN path.
  class PtyPair
  {
  public:
    PtyPair();
    ~PtyPair();

    PtyPair(const PtyPair&) = delete;
    PtyPair& operator=(const PtyPair&) = delete;

    /// Path of the slave side, e.g. /dev/pts/7.
    const std::string& slavePath() const { return slave_path_; }

    /// File descriptor of the master side, or -1 after hangup().
    int peerFd() const { return peer_fd_; }

    /// Read bytes that the device wrote to the slave side. Returns -1 on error.
    ssize_t readPeer(void* buffer, size_t length);

    /// Write bytes that the connected device should read from the slave side.
    ssize_t writePeer(const void* buffer, size_t length);

    /// Close the master side, simulating a remote hangup. Idempotent.
    void hangup();

  private:
    int peer_fd_ = -1;
    std::string slave_path_;
  };

  /// Call SerialDevice::readData() until it returns a non-zero result or the
  /// attempt budget is exhausted, then return the last result. A non-zero
  /// result is returned immediately; 0 means "no data available" and is
  /// retried because PTY data may not be visible on the very first poll.
  int readWithRetry(pendarlab::lib::comm::transport::SerialDevice& device,
                    uint8_t* buffer,
                    unsigned int buffer_size,
                    int attempts = 500);

  /// Call PtyPair::readPeer() until it returns a positive result or the attempt
  /// budget is exhausted, then return the last result.
  int readPeerWithRetry(PtyPair& pair, void* buffer, size_t length, int attempts = 500);

} // namespace serial_device_test

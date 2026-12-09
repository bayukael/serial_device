#include "pty_pair.h"

#include <fcntl.h>
#include <stdlib.h>
#include <unistd.h>

#include <cerrno>
#include <stdexcept>

namespace serial_device_test
{
  PtyPair::PtyPair()
  {
    peer_fd_ = posix_openpt(O_RDWR | O_NOCTTY);
    if (peer_fd_ < 0) {
      throw std::runtime_error("posix_openpt() failed");
    }
    if (grantpt(peer_fd_) != 0) {
      close(peer_fd_);
      throw std::runtime_error("grantpt() failed");
    }
    if (unlockpt(peer_fd_) != 0) {
      close(peer_fd_);
      throw std::runtime_error("unlockpt() failed");
    }
    char* name = ptsname(peer_fd_);
    if (name == nullptr) {
      close(peer_fd_);
      throw std::runtime_error("ptsname() failed");
    }
    slave_path_ = name;
  }

  PtyPair::~PtyPair()
  {
    hangup();
  }

  ssize_t PtyPair::readPeer(void* buffer, size_t length)
  {
    if (peer_fd_ < 0) {
      errno = EBADF;
      return -1;
    }
    return read(peer_fd_, buffer, length);
  }

  ssize_t PtyPair::writePeer(const void* buffer, size_t length)
  {
    if (peer_fd_ < 0) {
      errno = EBADF;
      return -1;
    }
    return write(peer_fd_, buffer, length);
  }

  void PtyPair::hangup()
  {
    if (peer_fd_ >= 0) {
      close(peer_fd_);
      peer_fd_ = -1;
    }
  }

  int readWithRetry(pendarlab::lib::comm::transport::SerialDevice& device,
                    uint8_t* buffer,
                    unsigned int buffer_size,
                    int attempts)
  {
    int last_result = 0;
    for (int i = 0; i < attempts; ++i) {
      last_result = device.readData(buffer, buffer_size);
      if (last_result != 0) {
        return last_result;
      }
      usleep(1000);
    }
    return last_result;
  }

  int readPeerWithRetry(PtyPair& pair, void* buffer, size_t length, int attempts)
  {
    int last_result = 0;
    for (int i = 0; i < attempts; ++i) {
      last_result = static_cast<int>(pair.readPeer(buffer, length));
      if (last_result > 0) {
        return last_result;
      }
      usleep(1000);
    }
    return last_result;
  }

} // namespace serial_device_test

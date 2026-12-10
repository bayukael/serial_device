#include "serial_device/SerialDevice.h"

#include <cerrno>  // errno, EIO
#include <fcntl.h> // Contains file controls like O_RDWR
#include <mutex>
#include <string>
#include <termios.h> // Contains POSIX terminal control definitions
#include <unistd.h>  // write(), read(), close()

namespace pendarlab::lib::comm::transport
{
  enum class ConfigResult {
    SUCCESS,
    DEVICE_IS_CLOSED,
    TERMIOS_ERROR,
    BAUDRATE_IS_NOT_SET,
  };

  struct SerialDevice::SerialDeviceImpl {
    std::mutex fd_mutex_;
    int device_desc_;
    State status_ = State::CLOSED;
    std::string device_path_;
    BaudRate baud_rate_;
    Parity parity_ = Parity::NONE;
    StopBits stop_bits_ = StopBits::ONE;
    NumOfBitsPerByte num_of_bits_per_byte_ = NumOfBitsPerByte::EIGHT;
    bool use_hardware_flow_control_ = false;
    bool use_software_flow_control_ = false;
    RWMode rw_mode_ = RWMode::BOTH;
    uint8_t vmin_ = 1;   // read() will block until it gets this number of byte
    uint8_t vtime_ = 10; // read() will block until this number of time in deciseconds. 10 deciseconds means 1 second.

    ConfigResult configure();
  };

  ConfigResult SerialDevice::SerialDeviceImpl::configure()
  {
    if (status_ == State::CLOSED) {
      return ConfigResult::DEVICE_IS_CLOSED;
    }
    termios tty;
    if (tcgetattr(device_desc_, &tty) != 0) {
      // One possibility to enter this state is when device_desc is not a terminal device (not a serial port, pseudoterminal, console, or
      // any terminal)
      return ConfigResult::TERMIOS_ERROR;
    }

    speed_t baud_rate;
    switch (baud_rate_) {
      case BaudRate::B_UNSET: return ConfigResult::BAUDRATE_IS_NOT_SET;

      case BaudRate::B_50: baud_rate = B50; break;

      case BaudRate::B_75: baud_rate = B75; break;

      case BaudRate::B_110: baud_rate = B110; break;

      case BaudRate::B_134: baud_rate = B134; break;

      case BaudRate::B_150: baud_rate = B150; break;

      case BaudRate::B_200: baud_rate = B200; break;

      case BaudRate::B_300: baud_rate = B300; break;

      case BaudRate::B_600: baud_rate = B600; break;

      case BaudRate::B_1200: baud_rate = B1200; break;

      case BaudRate::B_1800: baud_rate = B1800; break;

      case BaudRate::B_2400: baud_rate = B2400; break;

      case BaudRate::B_4800: baud_rate = B4800; break;

      case BaudRate::B_9600: baud_rate = B9600; break;

      case BaudRate::B_19200: baud_rate = B19200; break;

      case BaudRate::B_38400: baud_rate = B38400; break;

      case BaudRate::B_57600: baud_rate = B57600; break;

      case BaudRate::B_115200: baud_rate = B115200; break;

      case BaudRate::B_230400: baud_rate = B230400; break;

      case BaudRate::B_460800: baud_rate = B460800; break;

      case BaudRate::B_500000: baud_rate = B500000; break;

      case BaudRate::B_576000: baud_rate = B576000; break;

      case BaudRate::B_921600: baud_rate = B921600; break;

      case BaudRate::B_1000000: baud_rate = B1000000; break;

      case BaudRate::B_1152000: baud_rate = B1152000; break;

      case BaudRate::B_1500000: baud_rate = B1500000; break;

      case BaudRate::B_2000000: baud_rate = B2000000; break;

      case BaudRate::B_2500000: baud_rate = B2500000; break;

      case BaudRate::B_3000000: baud_rate = B3000000; break;

      case BaudRate::B_3500000: baud_rate = B3500000; break;

      case BaudRate::B_4000000: baud_rate = B4000000; break;
    }
    cfsetispeed(&tty, baud_rate);
    cfsetospeed(&tty, baud_rate);

    if (use_hardware_flow_control_) {
      tty.c_cflag |= CRTSCTS; // Enable RTS/CTS hardware flow control
    } else {
      tty.c_cflag &= ~CRTSCTS; // Disable RTS/CTS hardware flow control (most common)
    }

    tty.c_cflag &= ~CSIZE; // Clear the character size bits before applying the new size
    switch (num_of_bits_per_byte_) {
      case NumOfBitsPerByte::FIVE: tty.c_cflag |= CS5; break;

      case NumOfBitsPerByte::SIX: tty.c_cflag |= CS6; break;

      case NumOfBitsPerByte::SEVEN: tty.c_cflag |= CS7; break;

      case NumOfBitsPerByte::EIGHT: tty.c_cflag |= CS8; break;
    }

    switch (parity_) {
      case Parity::NONE:
        tty.c_cflag &= ~PARENB; // Clear parity bit, disabling parity (most common)
        break;

      case Parity::ODD:
        tty.c_cflag |= PARENB;  // Enable parity
        tty.c_cflag |= PARODD;  // Use odd parity
        break;

      case Parity::EVEN:
        tty.c_cflag |= PARENB;  // Enable parity
        tty.c_cflag &= ~PARODD; // Use even parity
        break;
    }

    tty.c_cc[VMIN] = vmin_;
    tty.c_cc[VTIME] = vtime_;

    if (use_software_flow_control_) {
      tty.c_iflag |= (IXON | IXOFF | IXANY); // Turn on software flow control
    } else {
      tty.c_iflag &= ~(IXON | IXOFF | IXANY); // Turn off software flow control
    }

    switch (stop_bits_) {
      case StopBits::ONE:
        tty.c_cflag &= ~CSTOPB; // Use only one stop bit used in communication (most common)
        break;

      case StopBits::TWO:
        tty.c_cflag |= CSTOPB; // Use two stop bits used in communication
        break;
    }

    tty.c_cflag |= CREAD;                                                        // Enable Receiver
    tty.c_lflag &= ~ICANON;                                                      // Use non-canonical mode, i.e. just read the data in raw
    tty.c_lflag &= ~ECHO;                                                        // Do not echo input characters
    tty.c_lflag &= ~ISIG;                                                        // Do not process signal character
    tty.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL); // Turn off special handling of bytes on receive
    tty.c_oflag &= ~OPOST; // Prevent special interpretation of output bytes (e.g. newline chars)
    tty.c_oflag &= ~ONLCR; // Prevent conversion of newline to carriage return/line feed

    if (tcsetattr(device_desc_, TCSANOW, &tty) != 0) {
      return ConfigResult::TERMIOS_ERROR;
    }

    return ConfigResult::SUCCESS;
  }

  SerialDevice::SerialDevice() : p_impl_(std::make_unique<SerialDevice::SerialDeviceImpl>())
  {
  }

  SerialDevice::~SerialDevice()
  {
    disconnect();
  }

  bool SerialDevice::setBaudRate(BaudRate val)
  {
    p_impl_->baud_rate_ = val;
    ConfigResult res = p_impl_->configure();
    // DEVICE_IS_CLOSED is accepted because eventually when the connect() is called, the settings will be applied
    return (res == ConfigResult::SUCCESS || res == ConfigResult::DEVICE_IS_CLOSED) ? true : false;
  }

  bool SerialDevice::setHardwareFlowControl(bool use)
  {
    p_impl_->use_hardware_flow_control_ = use;
    ConfigResult res = p_impl_->configure();
    // DEVICE_IS_CLOSED is accepted because eventually when the connect() is called, the settings will be applied
    return (res == ConfigResult::SUCCESS || res == ConfigResult::DEVICE_IS_CLOSED) ? true : false;
  }

  bool SerialDevice::setNumOfBitsPerByte(NumOfBitsPerByte val)
  {
    p_impl_->num_of_bits_per_byte_ = val;
    ConfigResult res = p_impl_->configure();
    // DEVICE_IS_CLOSED is accepted because eventually when the connect() is called, the settings will be applied
    return (res == ConfigResult::SUCCESS || res == ConfigResult::DEVICE_IS_CLOSED) ? true : false;
  }

  bool SerialDevice::setParity(Parity val)
  {
    p_impl_->parity_ = val;
    ConfigResult res = p_impl_->configure();
    // DEVICE_IS_CLOSED is accepted because eventually when the connect() is called, the settings will be applied
    return (res == ConfigResult::SUCCESS || res == ConfigResult::DEVICE_IS_CLOSED) ? true : false;
  }

  bool SerialDevice::setReadConfig(uint8_t vmin, uint8_t vtime)
  {
    p_impl_->vmin_ = vmin;
    p_impl_->vtime_ = vtime;
    ConfigResult res = p_impl_->configure();
    // DEVICE_IS_CLOSED is accepted because eventually when the connect() is called, the settings will be applied
    return (res == ConfigResult::SUCCESS || res == ConfigResult::DEVICE_IS_CLOSED) ? true : false;
  }

  bool SerialDevice::setSoftwareFlowControl(bool use)
  {
    p_impl_->use_software_flow_control_ = use;
    ConfigResult res = p_impl_->configure();
    // DEVICE_IS_CLOSED is accepted because eventually when the connect() is called, the settings will be applied
    return (res == ConfigResult::SUCCESS || res == ConfigResult::DEVICE_IS_CLOSED) ? true : false;
  }

  bool SerialDevice::setStopBits(StopBits val)
  {
    p_impl_->stop_bits_ = val;
    ConfigResult res = p_impl_->configure();
    // DEVICE_IS_CLOSED is accepted because eventually when the connect() is called, the settings will be applied
    return (res == ConfigResult::SUCCESS || res == ConfigResult::DEVICE_IS_CLOSED) ? true : false;
  }

  std::string SerialDevice::getDevicePath()
  {
    return p_impl_->device_path_;
  }

  SerialDevice::State SerialDevice::status()
  {
    return p_impl_->status_;
  }

  bool SerialDevice::connect(const std::string& device_path, const RWMode& rw_mode)
  {
    if (p_impl_->status_ == State::OPEN) {
      // Already connected: leave the existing connection untouched. The caller must call disconnect() before connecting again.
      return false;
    }
    // O_NDELAY is used so that if read() is called and there is no data available, read() will return -1 and if the connection is
    // interrupted, read() will return 0. Reference: https://pubs.opengroup.org/onlinepubs/9699919799/basedefs/V1_chap11.html
    int mode = O_NOCTTY | O_NDELAY;
    switch (rw_mode) {
      case RWMode::READ_ONLY: mode |= O_RDONLY; break;

      case RWMode::WRITE_ONLY: mode |= O_WRONLY; break;

      case RWMode::BOTH: mode |= O_RDWR; break;
    }
    p_impl_->device_path_ = device_path;
    p_impl_->rw_mode_ = rw_mode;
    p_impl_->device_desc_ = open(device_path.c_str(), mode);
    if (p_impl_->device_desc_ < 0) {
      p_impl_->status_ = State::CLOSED;
      return false;
    }
    p_impl_->status_ = State::OPEN;
    ConfigResult res = p_impl_->configure();

    // We have to disconnect to close the file when the configuration is not successfully set
    // One possibility is when p_impl_->device_desc_ is not a terminal device
    if (res != ConfigResult::SUCCESS) {
      disconnect();
    }

    return (res == ConfigResult::SUCCESS) ? true : false;
  }

  bool SerialDevice::disconnect()
  {
    if (p_impl_->status_ == State::OPEN) {
      p_impl_->status_ = State::CLOSED;
      // disconnect() is unconditional: it always ends in CLOSED and always returns true, so a close() failure is not
      // reported. Do not retry close() either; on POSIX the descriptor state after a failed close is uncertain and a
      // retry can close a descriptor that has already been reused.
      (void)close(p_impl_->device_desc_);
    }
    // Always end in CLOSED, including from DISCONNECTED. The read-hangup path
    // already closed the descriptor before setting DISCONNECTED, so we must not
    // close() again here: the descriptor number may have been reused.
    p_impl_->status_ = State::CLOSED;
    return true;
  }

  int SerialDevice::readData(uint8_t* read_buffer, unsigned int buffer_size)
  {
    std::lock_guard<std::mutex> lock(p_impl_->fd_mutex_);
    // Check the state and mode before read() so these error returns never operate on the descriptor. On a device that was
    // never connected, device_desc_ is uninitialized; the checks make it unreachable from the CLOSED/WRITE_ONLY/DISCONNECTED
    // returns.
    if (p_impl_->status_ == State::CLOSED) {
      return -3;
    }
    if (p_impl_->rw_mode_ == RWMode::WRITE_ONLY) {
      return -2;
    }
    if (p_impl_->status_ == State::DISCONNECTED) {
      return -1;
    }
    // A zero-length read is a no-op. It must not call read(): read(fd, buf, 0) returns 0, which is also how a remote
    // hangup is reported below. The state/mode checks above run first so a zero-length call still reports CLOSED,
    // the wrong mode, and DISCONNECTED.
    if (buffer_size == 0) {
      return 0;
    }
    // When a terminal device is disconnected, any read() operation will return 0.
    // Reference: https://pubs.opengroup.org/onlinepubs/009656599/toc.pdf, page 120, chapter 9.1.10. Modem Disconnect
    //
    // Because O_NDELAY is set, if read() is called and there is no data available, read() will return -1 with
    // EAGAIN/EWOULDBLOCK.
    // Reference: https://pubs.opengroup.org/onlinepubs/9699919799/basedefs/V1_chap11.html
    errno = 0;
    int read_status = read(p_impl_->device_desc_, read_buffer, buffer_size);
    // Capture errno immediately after read(); nothing between here and the returns below may overwrite it.
    int read_errno = errno;

    if (read_status == 0) {
      disconnect();
      p_impl_->status_ = State::DISCONNECTED;
      return -1;
    }
    if (read_status == -1) {
      if (read_errno == EAGAIN || read_errno == EWOULDBLOCK) {
        // The descriptor is non-blocking (O_NDELAY) and no data is available right now.
        return 0;
      }
      if (read_errno == EINTR) {
        // Interrupted before any byte was read: report "no data"; the caller may retry.
        return 0;
      }
      // A read I/O error that is not a remote hangup and not "no data". Leave the device OPEN and preserve errno for
      // the caller. Restoring it explicitly guards against future edits adding calls that clobber it.
      errno = read_errno;
      return -4;
    }
    return read_status;
  }

  int SerialDevice::writeData(const uint8_t* write_buffer, unsigned int length)
  {
    std::lock_guard<std::mutex> lock(p_impl_->fd_mutex_);
    if (p_impl_->status_ == State::CLOSED) {
      return -3;
    }
    if (p_impl_->rw_mode_ == RWMode::READ_ONLY) {
      return -2;
    }
    if (p_impl_->status_ == State::DISCONNECTED) {
      return -1;
    }
    // A zero-length write is a no-op. Do not call write() or tcdrain(), and do not change the state. The state/mode
    // checks above run first so a zero-length call still reports CLOSED, the wrong mode, and DISCONNECTED.
    if (length == 0) {
      return 0;
    }
    errno = 0;
    int bytes_written = static_cast<int>(write(p_impl_->device_desc_, write_buffer, length));
    // Capture errno before tcdrain() can overwrite it. A hung-up terminal device makes write() fail with EIO; that is how
    // a remote hangup is detected on the write path (read() reports 0 on the same condition).
    int write_errno = errno;
    if (bytes_written == -1 && write_errno == EIO) {
      // The state is still OPEN, so disconnect() closes the descriptor. disconnect() is unconditional, so its return
      // value carries no failure information and is ignored here.
      disconnect();
      p_impl_->status_ = State::DISCONNECTED;
      return -1;
    }
    if (bytes_written == -1) {
      // Any other write failure — including EAGAIN/EWOULDBLOCK when the output queue is full — is a generic I/O error.
      // The device stays OPEN (a full queue is not a hangup) and errno is preserved for the caller.
      errno = write_errno;
      return -4;
    }
    tcdrain(p_impl_->device_desc_);
    return bytes_written;
  }
} // namespace pendarlab::lib::comm::transport
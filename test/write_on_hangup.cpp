// Experiment: what does write(2) return when the terminal fd has been hung up?
//
// This is a manual experiment helper, not a GoogleTest. It is intentionally not
// wired into CMakeLists.txt (same as read_serial.cpp).
//
// Build:
//   g++ -std=c++17 -Wall -Wextra -O0 -g test/write_on_hangup.cpp -o /tmp/write_on_hangup
// Run:
//   timeout 10 /tmp/write_on_hangup
//
// A hangup is simulated the realistic way: open a PTY pair, keep the slave (the
// side a serial device path like /dev/ttyUSB0 would represent), then close the
// master end so the slave is hung up.
//
// For each case it prints the write() return value, errno, and whether SIGHUP or
// SIGPIPE was delivered. A read() after hangup is also probed because it directly
// affects how SerialDevice detects disconnection.
//
// Observed on Linux (PTY, raw mode, master closed):
//   - write(slave) -> -1, errno = EIO, no SIGHUP, no SIGPIPE (blocking or O_NONBLOCK)
//   - read(slave)  -> 0 (EOF-like), regardless of blocking mode
//   - read(O_NONBLOCK) with master still open and no data -> -1, errno = EAGAIN
//   - writing to the master after the slave is closed -> succeeds (data discarded)
// So on a hung-up tty, write() fails with EIO while read() reports 0, and the
// 0 is only unambiguous if the fd is kept non-blocking (otherwise a VMIN/VTIME
// timeout also yields 0).

#include <cerrno>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <stdlib.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

namespace
{
  volatile sig_atomic_t g_got_sighup = 0;
  volatile sig_atomic_t g_got_sigpipe = 0;

  void onSignal(int signo)
  {
    if (signo == SIGHUP) {
      g_got_sighup = 1;
    } else if (signo == SIGPIPE) {
      g_got_sigpipe = 1;
    }
  }

  void installSignalHandlers()
  {
    struct sigaction sa;
    std::memset(&sa, 0, sizeof(sa));
    sa.sa_handler = onSignal;
    sigemptyset(&sa.sa_mask);
    // No SA_RESTART: we want to see EINTR if a signal actually interrupts write().
    sa.sa_flags = 0;
    sigaction(SIGHUP, &sa, nullptr);
    sigaction(SIGPIPE, &sa, nullptr);
  }

  // Opens a PTY pair. `master` is the "remote end", `slave` is the device fd.
  bool makePty(int& master, int& slave)
  {
    master = posix_openpt(O_RDWR | O_NOCTTY);
    if (master < 0) {
      std::perror("posix_openpt");
      return false;
    }
    if (grantpt(master) != 0) {
      std::perror("grantpt");
      close(master);
      return false;
    }
    if (unlockpt(master) != 0) {
      std::perror("unlockpt");
      close(master);
      return false;
    }
    const char* name = ptsname(master);
    if (name == nullptr) {
      std::perror("ptsname");
      close(master);
      return false;
    }
    slave = open(name, O_RDWR | O_NOCTTY);
    if (slave < 0) {
      std::perror("open(slave)");
      close(master);
      return false;
    }
    return true;
  }

  // Put the slave in raw mode so it looks like the SerialDevice configuration.
  void makeRaw(int fd)
  {
    termios tty;
    if (tcgetattr(fd, &tty) != 0) {
      std::printf("  (tcgetattr failed: errno=%d %s)\n", errno, std::strerror(errno));
      return;
    }
    cfmakeraw(&tty);
    if (tcsetattr(fd, TCSANOW, &tty) != 0) {
      std::printf("  (tcsetattr failed: errno=%d %s)\n", errno, std::strerror(errno));
    }
  }

  const char* blockingLabel(int fd)
  {
    int flags = fcntl(fd, F_GETFL);
    return (flags != -1 && (flags & O_NONBLOCK) != 0) ? "O_NONBLOCK" : "blocking";
  }

  void resetSignals()
  {
    g_got_sighup = 0;
    g_got_sigpipe = 0;
  }

  void doWrite(const char* label, int fd)
  {
    resetSignals();
    errno = 0;
    const char payload[] = "hello";
    ssize_t n = write(fd, payload, sizeof(payload) - 1);
    int saved_errno = errno;
    std::printf(
        "  %-38s write()=%zd errno=%d(%s) SIGHUP=%d SIGPIPE=%d\n", label, n, saved_errno,
        (saved_errno == 0) ? "no error" : std::strerror(saved_errno), (int)g_got_sighup, (int)g_got_sigpipe);
  }

  void doRead(const char* label, int fd)
  {
    resetSignals();
    errno = 0;
    char buf[16];
    ssize_t n = read(fd, buf, sizeof(buf));
    int saved_errno = errno;
    std::printf(
        "  %-38s read()=%zd  errno=%d(%s) SIGHUP=%d SIGPIPE=%d\n", label, n, saved_errno,
        (saved_errno == 0) ? "no error" : std::strerror(saved_errno), (int)g_got_sighup, (int)g_got_sigpipe);
  }

  // Case 1: baseline, both ends open.
  void baselineWrite()
  {
    std::printf("[1] Baseline: write to slave while master is open\n");
    int master = -1;
    int slave = -1;
    if (!makePty(master, slave)) {
      return;
    }
    makeRaw(slave);
    std::printf("  slave fd mode: %s\n", blockingLabel(slave));
    doWrite("write(slave) master open", slave);
    close(slave);
    close(master);
  }

  // Case 2: master closed (hangup), blocking slave.
  void hangupBlockingWrite()
  {
    std::printf("[2] Hangup: close master, then write to blocking slave\n");
    int master = -1;
    int slave = -1;
    if (!makePty(master, slave)) {
      return;
    }
    makeRaw(slave);
    std::printf("  slave fd mode: %s\n", blockingLabel(slave));
    close(master); // hang up the slave
    doWrite("write(blocking slave) after hangup", slave);
    close(slave);
  }

  // Case 3: master closed (hangup), non-blocking slave.
  void hangupNonBlockingWrite()
  {
    std::printf("[3] Hangup: close master, then write to O_NONBLOCK slave\n");
    int master = -1;
    int slave = -1;
    if (!makePty(master, slave)) {
      return;
    }
    makeRaw(slave);
    int flags = fcntl(slave, F_GETFL);
    fcntl(slave, F_SETFL, flags | O_NONBLOCK);
    std::printf("  slave fd mode: %s\n", blockingLabel(slave));
    close(master); // hang up the slave
    doWrite("write(O_NONBLOCK slave) after hangup", slave);
    doWrite("write(O_NONBLOCK slave) after hangup, again", slave);
    close(slave);
  }

  // Case 4: hang up explicitly via ioctl instead of closing the master.
  void ioctlHangupWrite()
  {
    std::printf("[4] Hangup via ioctl(TIOCVHANGUP), then write to slave\n");
    int master = -1;
    int slave = -1;
    if (!makePty(master, slave)) {
      return;
    }
    makeRaw(slave);
    errno = 0;
#ifdef TIOCVHANGUP
    int rc = ioctl(slave, TIOCVHANGUP);
    std::printf("  ioctl(slave, TIOCVHANGUP) = %d errno=%d(%s)\n", rc, errno, std::strerror(errno));
#else
    std::printf("  TIOCVHANGUP is not defined on this platform\n");
#endif
    doWrite("write(slave) after TIOCVHANGUP", slave);
    close(slave);
    close(master);
  }

  // Case 5: read behaviour after hangup (context for SerialDevice's detection).
  void hangupRead()
  {
    std::printf("[5] Context: read() from a hung-up slave\n");
    int master = -1;
    int slave = -1;
    if (!makePty(master, slave)) {
      return;
    }
    makeRaw(slave);
    close(master); // hang up the slave
    doRead("read() after hangup (first)", slave);
    doRead("read() after hangup (second)", slave);
    close(slave);
  }

  // Case 5b: SerialDevice opens with O_NDELAY/O_NONBLOCK, so compare
  // "no data yet" (EAGAIN) against "hung up" (0) on a non-blocking slave.
  void nonBlockingReadContrast()
  {
    std::printf("[5b] Context: non-blocking read, master open vs master closed\n");
    int master = -1;
    int slave = -1;
    if (!makePty(master, slave)) {
      return;
    }
    makeRaw(slave);
    int flags = fcntl(slave, F_GETFL);
    fcntl(slave, F_SETFL, flags | O_NONBLOCK);
    doRead("read(O_NONBLOCK) master open, no data", slave);
    close(master); // hang up the slave
    doRead("read(O_NONBLOCK) master closed", slave);
    close(slave);
  }

  // Case 6: reverse direction, write to the master after the slave is closed.
  void slaveClosedWrite()
  {
    std::printf("[6] Reverse: close slave, then write to master\n");
    int master = -1;
    int slave = -1;
    if (!makePty(master, slave)) {
      return;
    }
    makeRaw(slave);
    close(slave);
    doWrite("write(master) after slave closed", master);
    close(master);
  }
} // namespace

int main()
{
  installSignalHandlers();

  baselineWrite();
  std::printf("\n");
  hangupBlockingWrite();
  std::printf("\n");
  hangupNonBlockingWrite();
  std::printf("\n");
  ioctlHangupWrite();
  std::printf("\n");
  hangupRead();
  std::printf("\n");
  nonBlockingReadContrast();
  std::printf("\n");
  slaveClosedWrite();

  return 0;
}

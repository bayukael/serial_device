# serial_device

A library for talking to serial devices on Linux, using POSIX termios under the hood. It wraps the common serial configuration knobs (baud rate, parity, stop bits, flow control, etc.) behind a simple object-oriented interface.

## What it does

`SerialDevice` lets you:

- **configure** the port before opening it: baud rate, number of bits per byte, parity, stop bits, hardware/software flow control, and the `VMIN`/`VTIME` read behaviour
- **connect** to a device path in read-only, write-only, or read/write mode
- **read** data into a caller-supplied buffer
- **write** data from a caller-supplied buffer
- **disconnect** and query the current state

The class uses the PIMPL idiom, so the public header has no platform-specific includes.

## Quick start (build)

Requires CMake >= 3.13, a C++17 compiler, and GoogleTest (`find_package(GTest CONFIG REQUIRED)`).

```bash
cmake -S . -B build -G Ninja
cmake --build build
./build/serial_device_test    # GoogleTest runner
# or, equivalently
ctest --test-dir build --output-on-failure
```

Run a single test with a GTest filter:

```bash
./build/serial_device_test --gtest_filter='ConnectTest.*'
```

There are no lint/format targets; building and running `serial_device_test` is the only verification.

## Intended behavior

[`docs/intended_behavior.md`](docs/intended_behavior.md) is the specification of what the library is supposed to do: the `set*()` semantics, `connect()`/`disconnect()`, the `readData()`/`writeData()` return-code tables, the state machine, and how a remote hangup is detected. It describes *intended* behavior, which may differ from the current implementation. Known differences are listed in that document; they are not fixed by the test suite and are meant to be handled by follow-up tasks.

## Install

Install the library straight into a prefix:

```bash
cmake -S . -B build -G Ninja -DCMAKE_INSTALL_PREFIX=<prefix>
cmake --build build
cmake --install build
```

This installs with this layout:

```
<prefix>/
  include/serial_device/SerialDevice.h   # public header
  include/serial_device/Version.h        # version header
  lib/libpendarlab-serial_device.so.1.0.0
  lib/cmake/PendarlabSerialDevice        # CMake package config
```

## Using the library from another project

The library installs as the CMake package `PendarlabSerialDevice` (exported target `pendarlab::SerialDevice`). Point `CMAKE_PREFIX_PATH` at the install prefix and request it from `find_package`:

```bash
cmake -S my_app -B build -DCMAKE_PREFIX_PATH=<prefix>
```

```cmake
find_package(PendarlabSerialDevice REQUIRED)
target_link_libraries(my_app PRIVATE pendarlab::SerialDevice)
```

Example usage:

```cpp
#include <serial_device/SerialDevice.h>

using namespace pendarlab::lib::comm::transport;

SerialDevice serial;

serial.setBaudRate(SerialDevice::BaudRate::B_115200);
serial.setNumOfBitsPerByte(SerialDevice::NumOfBitsPerByte::EIGHT);
serial.setParity(SerialDevice::Parity::NONE);
serial.setStopBits(SerialDevice::StopBits::ONE);

if (serial.connect("/dev/ttyUSB0", SerialDevice::RWMode::BOTH)) {
  uint8_t tx = 0x41;
  serial.writeData(&tx, sizeof(tx));

  uint8_t rx = 0;
  serial.readData(&rx, sizeof(rx));
}

serial.disconnect();
```

## Tests

The suite is built as `serial_device_test` and registered with CTest. The tests are grouped by behavior in `test/`:

| File | Covers |
| --- | --- |
| `serial_device_set_test.cpp` | `set*()` return values and that settings stored while CLOSED are applied at `connect()` |
| `serial_device_connect_test.cpp` | `connect()` success/failure paths, from CLOSED/DISCONNECTED, and while already OPEN |
| `serial_device_disconnect_test.cpp` | `disconnect()` from CLOSED/OPEN/DISCONNECTED and idempotency |
| `serial_device_read_test.cpp` | the `readData()` return-code matrix |
| `serial_device_write_test.cpp` | the `writeData()` return-code matrix |
| `serial_device_state_test.cpp` | the OPEN/DISCONNECTED/CLOSED state machine |
| `serial_device_hangup_test.cpp` | remote-hangup detection through `readData()`/`writeData()` |

Every test creates its own PTY pair with `posix_openpt()`/`grantpt()`/`unlockpt()` (see `test/support/pty_pair.h`) and closes it on teardown; no `socat` and no pre-created `/tmp/ptyN` paths are involved. Non-terminal paths use `/dev/null` and a regular file, so the failure paths are reached with real devices instead of mocks.

The tests are a direct translation of [`docs/intended_behavior.md`](docs/intended_behavior.md). Where the current implementation does not yet satisfy the intended behavior, the test is skipped with `GTEST_SKIP()` and names the discrepancy. The `setNumOfBitsPerByte()` and `setParity()` tests are also skipped, but for platform reasons: Linux pseudoterminals force 8-bit characters and clear `PARENB`, so a 7-bit setting or an enabled parity cannot be observed; the implementation applies both and the properties are verified by code inspection. D8 is verified by code inspection only, because observing it reliably from outside the library would require assumptions that do not hold (such as inducing a `close()` failure); it is labelled as inspection-only in the document. This keeps the suite result unambiguous: a run passes, and every skipped test is listed with its reason.


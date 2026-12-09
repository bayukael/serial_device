# Intended behavior of `SerialDevice`

This document describes the **intended** behavior of the `serial_device` library. It is a specification, not a description of the current implementation: the current code may differ from what is written here. Where it does, the implementation is wrong and the difference is recorded in [Known discrepancies](#known-discrepancies).

The automated tests in `test/` are a direct translation of this document. Tests for intended behavior that the current implementation does not yet satisfy are marked as skipped with `GTEST_SKIP()` and name the discrepancy they cover, so a test run has an unambiguous result. One discrepancy, D8, cannot be observed reliably from outside the library; it is verified by code inspection only and is labelled as such in the discrepancy table. The `setNumOfBitsPerByte()` and `setParity()` tests are also skipped, but for platform reasons rather than implementation gaps: Linux pseudoterminals force 8-bit characters and clear `PARENB`, so a stored 7-bit size or an enabled parity cannot be read back, and both behaviors are verified by code inspection.

## Configuration functions (`set*()`)

The configuration functions are:

- `setBaudRate(BaudRate)`
- `setHardwareFlowControl(bool)`
- `setNumOfBitsPerByte(NumOfBitsPerByte)`
- `setParity(Parity)`
- `setReadConfig(uint8_t vmin, uint8_t vtime)`
- `setSoftwareFlowControl(bool)`
- `setStopBits(StopBits)`

Intended behavior:

- Return `true` while the device is **CLOSED**. The setting is stored and applied when `connect()` is called.
- When the device is **OPEN**, return `false` if the device is not a terminal device or the setting cannot be applied, and `true` otherwise.
- Applying settings does not change the connection state.
- `setNumOfBitsPerByte()` is applied both at `connect()` for a value stored while **CLOSED** and when it is changed while **OPEN**, and the selected size replaces the previous one. On a Linux pseudoterminal the selected size cannot be observed through `tcgetattr()`, because the PTY driver forces 8-bit characters; this property is verified by code inspection.
- `setParity()` enables parity for `EVEN` and `ODD` in the same two situations: at `connect()` for a value stored while **CLOSED** and when it is changed while **OPEN**. On a Linux pseudoterminal the enable bit cannot be observed through `tcgetattr()`, because the PTY driver clears `PARENB`; this property is verified by code inspection.

> The "OPEN but not a terminal device" case cannot be reached through the public API, because `connect()` only succeeds on a terminal device. The non-terminal behavior is therefore exercised through `connect()` instead.

## `connect(path, mode)`

- Returns `true` only if `path` is a terminal device that can be opened and configured with valid settings (for example, a baud rate has been set).
- Returns `false` on a non-terminal device, when the device cannot be opened, or when configuration with valid settings fails.
- When the device is already **OPEN**, returns `false` and leaves the existing connection untouched. The caller must call `disconnect()` first.
- When **CLOSED** or **DISCONNECTED**, `connect()` is allowed.
- On failure, leaves the device **CLOSED**. It cleans up after itself; the caller does not need to call `disconnect()`.

## `disconnect()`

- Always returns `true`.
- Is idempotent.
- Always returns the device to **CLOSED**, regardless of the prior state (**CLOSED**, **OPEN**, or **DISCONNECTED**).

## `readData()`

`readData(uint8_t* buffer, unsigned int size)` returns:

| Return value | Meaning |
| --- | --- |
| `-3` | `SerialDevice` is **CLOSED** — it is not connected |
| `-2` | `SerialDevice` is **WRITE_ONLY** |
| `-1` | `SerialDevice` is **DISCONNECTED** — remote hangup |
| `0` | no data is available to read |
| `> 0` | the number of bytes read |

Each error code is returned **without operating on the file descriptor**: the state and mode are checked before `read()` is called. This property is verified by code inspection only; observing it from outside the library would require an unreliable assumption about descriptor reuse, so it is not an automated assertion.

## `writeData()`

`writeData(const uint8_t* buffer, unsigned int length)` returns:

| Return value | Meaning |
| --- | --- |
| `-3` | `SerialDevice` is **CLOSED** — it is not connected |
| `-2` | `SerialDevice` is **READ_ONLY** |
| `-1` | `SerialDevice` is **DISCONNECTED** — remote hangup |
| `0` | no data is written (for example, a zero-length write) |
| `> 0` | the number of bytes written |

Each error code is returned **without operating on the file descriptor**: the state and mode are checked before `write()` is called. Like the `readData()` property above, this is verified by code inspection only.

## State machine

| State | Meaning |
| --- | --- |
| **OPEN** | the device is connected through `connect()` |
| **DISCONNECTED** | the device was hung up by the remote |
| **CLOSED** | the device is not connected, OR was disconnected through `disconnect()`, OR after a failed `connect()` |

## Hangup detection

The user should be able to detect a remote hangup (**DISCONNECTED** state) by calling `readData()` or `writeData()`. When a remote hangup is detected, the state becomes **DISCONNECTED**, and subsequent `readData()`/`writeData()` calls return `-1` without operating on the file descriptor. The user can call `disconnect()` to return the device to **CLOSED**.

## Known discrepancies

The following are differences between the intended behavior above and the current implementation. Tests that assert the intended behavior are skipped and name the discrepancy ID. D8 is verified by code inspection only because it cannot be observed reliably from outside the library.

| ID | Intended behavior | Current behavior | Test |
| --- | --- | --- | --- |
| D8 | `disconnect()` always returns `true`. | `disconnect()` returns `false` if `close()` fails. | not covered by a test (a `close()` failure is not reliably inducible); observed by inspection |

### Other observations

- On a device that was never connected, `SerialDeviceImpl::device_desc_` is uninitialized. `readData()` checks the state and mode before calling `read()`, so the **CLOSED**, **WRITE_ONLY**, and **DISCONNECTED** returns never evaluate the descriptor; it is only used once the device is **OPEN**. The tests bring the device to **CLOSED** through `connect()` + `disconnect()` so they never touch an unknown descriptor.

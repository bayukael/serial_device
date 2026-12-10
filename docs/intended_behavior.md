# Intended behavior of `SerialDevice`

This document describes the **intended** behavior of the `serial_device` library. It is a specification, not a description of the current implementation: the current code may differ from what is written here. Where it does, the implementation is wrong and the difference is recorded in [Known discrepancies](#known-discrepancies).

The automated tests in `test/` are a direct translation of this document. A test for intended behavior that the current implementation does not yet satisfy is marked as skipped with `GTEST_SKIP()` and names the discrepancy it covers, so a test run has an unambiguous result; no such skips remain. The `setNumOfBitsPerByte()` and `setParity()` tests are still skipped, but for platform reasons rather than implementation gaps: Linux pseudoterminals force 8-bit characters and clear `PARENB`, so a stored 7-bit size or an enabled parity cannot be read back, and both behaviors are verified by code inspection. Their skip messages name the property they cover (`D6` and `D7`), not an open discrepancy.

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
| `-4` | a read I/O error other than the remote hangup; `errno` is preserved |
| `0` | no data is available to read |
| `> 0` | the number of bytes read |

The `-3` and `-2` returns, and the `-1` return for a device that is already **DISCONNECTED**, are produced **without operating on the file descriptor**: the state and mode are checked before `read()` is called. That ordering is verified by code inspection only; observing it from outside the library would require an unreliable assumption about descriptor reuse, so it is not an automated assertion. The `-4` return, and the `-1` that reports a hangup detected by `read()` returning `0`, necessarily follow the `read()` call and therefore do use the descriptor.

- **Zero-length read:** `readData(buffer, 0)` returns `0` without calling `read()` and without changing the state. The state and mode checks run first, so a zero-length call on a **CLOSED**, **WRITE_ONLY**, or **DISCONNECTED** device still returns `-3`, `-2`, or `-1`.
- **No data:** `readData()` returns `0` when `read()` would block (`EAGAIN`/`EWOULDBLOCK`), and when the call is interrupted before any byte is read (`EINTR`); the caller may retry in both cases.
- **`-4`:** any other `read()` failure (for example, an invalid buffer address reported as `EFAULT`) returns `-4`, leaves the device **OPEN**, and preserves `errno` (captured immediately after `read()`) so the caller can inspect it. A remote hangup is still reported as `-1`, never `-4`.

## `writeData()`

`writeData(const uint8_t* buffer, unsigned int length)` returns:

| Return value | Meaning |
| --- | --- |
| `-3` | `SerialDevice` is **CLOSED** — it is not connected |
| `-2` | `SerialDevice` is **READ_ONLY** |
| `-1` | `SerialDevice` is **DISCONNECTED** — remote hangup |
| `-4` | a write I/O error other than the remote hangup; `errno` is preserved |
| `0` | no data is written (for example, a zero-length write) |
| `> 0` | the number of bytes written; may be smaller than `length` |

The `-3` and `-2` returns, and the `-1` return for a device that is already **DISCONNECTED**, are produced **without operating on the file descriptor**: the state and mode are checked before `write()` is called. Like the `readData()` ordering above, this is verified by code inspection only. The `-4` return, and the `-1` that reports a hangup detected by `write()` failing with `EIO`, necessarily follow the `write()` call and therefore do use the descriptor.

- **Zero-length write:** `writeData(buffer, 0)` returns `0` without calling `write()` or `tcdrain()` and without changing the state. The state and mode checks run first, so a zero-length call on a **CLOSED**, **READ_ONLY**, or **DISCONNECTED** device still returns `-3`, `-2`, or `-1`.
- **Partial writes:** `writeData()` issues a single `write()` and does not loop. A positive return may be smaller than `length`, and the caller must loop until the whole buffer is written. There is no internal retry or timeout.
- **`-4` and backpressure:** a remote hangup is reported as `-1` (from `write()` failing with `EIO`) and still moves the device to **DISCONNECTED**. Any other `write()` failure — including `EAGAIN`/`EWOULDBLOCK` when the output queue is full — returns `-4`, leaves the device **OPEN**, and preserves `errno` (captured immediately after `write()`, before `tcdrain()`). A caller can therefore distinguish backpressure from a dead link by checking `status()` or `errno`.

## State machine

| State | Meaning |
| --- | --- |
| **OPEN** | the device is connected through `connect()` |
| **DISCONNECTED** | the device was hung up by the remote |
| **CLOSED** | the device is not connected, OR was disconnected through `disconnect()`, OR after a failed `connect()` |

## Hangup detection

The user should be able to detect a remote hangup (**DISCONNECTED** state) by calling `readData()` or `writeData()`. When a remote hangup is detected, the state becomes **DISCONNECTED**, and subsequent `readData()`/`writeData()` calls return `-1` without operating on the file descriptor. The user can call `disconnect()` to return the device to **CLOSED**.

## Known discrepancies

No open discrepancies remain. Every difference between the intended behavior above and the current implementation that was originally recorded here has been fixed, so no test is skipped with a discrepancy ID. The only remaining skips are the platform limitations described above; their skip messages mention `D6` and `D7` as the properties they cover, not as open discrepancies.

### Other observations

- On a device that was never connected, `SerialDeviceImpl::device_desc_` is uninitialized. `readData()` checks the state and mode before calling `read()`, so the **CLOSED**, **WRITE_ONLY**, and **DISCONNECTED** returns never evaluate the descriptor; it is only used once the device is **OPEN**. The tests bring the device to **CLOSED** through `connect()` + `disconnect()` so they never touch an unknown descriptor.

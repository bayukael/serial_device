# Intended behavior of `SerialDevice`

This document describes the **intended** behavior of the `serial_device` library. It is a specification, not a description of the current implementation: the current code may differ from what is written here. Where it does, the implementation is wrong and the difference is recorded in [Known discrepancies](#known-discrepancies).

The automated tests in `test/` are a direct translation of this document. Tests for intended behavior that the current implementation does not yet satisfy are marked as skipped with `GTEST_SKIP()` and name the discrepancy they cover (for example `D3`), so a test run has an unambiguous result. Two discrepancies, D5 and D8, cannot be observed reliably from outside the library; those are verified by code inspection only and are labelled as such in the discrepancy table.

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

Each error code is returned **without operating on the file descriptor**: the state and mode are checked before `read()` is called. This property is verified by code inspection only (see D5); observing it from outside the library would require an unreliable assumption about descriptor reuse, so it is not an automated assertion.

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

The following are differences between the intended behavior above and the current implementation. They are intentionally **not** fixed by this task; each one is a candidate for a follow-up fix task. Tests that assert the intended behavior are skipped and name the discrepancy ID. D5 and D8 are verified by code inspection only because they cannot be observed reliably from outside the library.

| ID | Intended behavior | Current behavior | Test |
| --- | --- | --- | --- |
| D1 | `connect()` while **OPEN** returns `false` and preserves the existing connection. | `connect()` while **OPEN** returns `true`, disconnects, and reconnects. | `ConnectTest.ConnectWhileOpenReturnsFalseAndPreservesConnection` |
| D2 | `disconnect()` from **DISCONNECTED** returns `true` and leaves the device **CLOSED**. | `disconnect()` returns `true` but the state remains **DISCONNECTED**. | `DisconnectTest.DisconnectFromDisconnectedReturnsTrueAndReturnsToClosed`, `HangupTest.DisconnectAfterDetectedHangupReturnsToClosed` |
| D3 | `writeData()` on a **CLOSED** device returns `-3`. | `writeData()` on a **CLOSED** device returns `-1`. | `WriteDataTest.WriteClosedReturnsMinusThree` |
| D4 | `writeData()` detects a remote hangup, moves the state to **DISCONNECTED**, and later calls return `-1`. | `writeData()` returns `-1` for the failed write but the state stays **OPEN**, so later calls keep operating on the descriptor. | `HangupTest.WriteDetectsHangupAndMarksDisconnected` |
| D5 | `readData()` checks state/mode before `read()`, so error returns never operate on the descriptor. | `readData()` calls `read()` first. A **CLOSED**/**DISCONNECTED** read therefore operates on a stale descriptor (which, on a device that was never connected, is uninitialized) and may block or consume data from a reused descriptor. | not covered by a test (observing it reliably from outside would require an assumption about descriptor reuse); observed by inspection |
| D6 | `setNumOfBitsPerByte()` is applied at `connect()`. | The `CSIZE` bits are OR-ed instead of cleared, so anything other than `EIGHT` (for example `SEVEN`) is not applied. | `SetConfigurationTest.NumOfBitsPerByteStoredWhileClosedIsAppliedAtConnect` |
| D7 | `setParity(EVEN/ODD)` enables parity at `connect()`. | `PARENB` is never set, so `EVEN` and `ODD` parity are not enabled (`NONE` works). | `SetConfigurationTest.ParityStoredWhileClosedIsAppliedAtConnect` |
| D8 | `disconnect()` always returns `true`. | `disconnect()` returns `false` if `close()` fails. | not covered by a test (a `close()` failure is not reliably inducible); observed by inspection |

### Other observations

- On a device that was never connected, `SerialDeviceImpl::device_desc_` is uninitialized. Combined with D5, any `readData()` call on a fresh **CLOSED** device may operate on an arbitrary descriptor. The tests bring the device to **CLOSED** through `connect()` + `disconnect()` so they never touch an unknown descriptor.

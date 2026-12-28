# Changelog

The format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project follows [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [5.0.0] - 2026-12-27

Written anew, with `atc_` for every name. The [README](README.md) lists every old
call with its new one, under "Coming from version 4".

### Changed

- **No malloc.** All it needs is one array you give to `atc_init()`. Version 4 took
  three times the buffer size from the heap, and more for each awaited text.
- **Every call returns an error that says what happened**: no answer, the module's own
  ERROR, an answer that did not fit, or bytes that were lost.
- The answer goes into your own array, not a pointer into the library's buffer.
- `ERROR`, `+CME ERROR:` and `+CMS ERROR:` end a command at once, without being named.
- The receive DMA may be circular, and goes on while the loop is busy.
- A DMA is no longer a must, neither to receive nor to send. The UART's interrupt does
  it as well.
- Events and slave commands are one table, with patterns such as `"+IPD,<id>,<len>:"`.
- A command is plain text, without a line end and without printf fields.
- Waits and the mutex go through [osal](https://github.com/nimaltd/osal), for bare
  metal, FreeRTOS and ThreadX. There is no configuration file any more.
- The licence is Apache 2.0.

### Added

- `atc_command_nb()`, `atc_command_data_nb()` and `atc_process()`, which never wait.
- `atc_command_data()`, for a command that asks for data with a prompt.
- Raw data of any length and with any byte in it, handed on in pieces.
- Commands whose result comes after the OK or before it.
- `atc_raw()` and `atc_write_data()`, for the transparent mode of a module and for PPP.
- `atc_stop()` and `atc_start()`, for Stop mode and for another baud rate.
- `atc_trace_cb()`, which sees every byte in both directions.
- Unit tests, with CI on every commit.
- `libnima.yml`, so [libNIMA](https://github.com/nimaltd/libNIMA) can install it.

### Fixed

- **A command threw away what had come before it**, so an SMS or a packet that arrived
  at the wrong moment was never told of.
- **A line it did not know was answered with `+ERROR`**, also as a master, so the module
  got commands nobody had written.
- Data with a zero in it was cut there, and data with `OK` in it ended a command.
- `ATC_DeInit()` did not give the transmit buffer back.
- It did not compile with ThreadX.
- In the first days of 5.0.0, `atc_command()` could wait for ever: when the command was
  refused at once, and another thread began `atc_write()` at that very moment.

## [4.3.0] - 2025-02-25

The last version of the old library.

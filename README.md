# 📡 at-command

[![CI](https://github.com/nimaltd/at-command/actions/workflows/ci.yml/badge.svg)](https://github.com/nimaltd/at-command/actions/workflows/ci.yml)
[![Stars](https://img.shields.io/github/stars/nimaltd/at-command?style=social)](https://github.com/nimaltd/at-command)
[![License](https://img.shields.io/badge/license-Apache--2.0-blue)](LICENSE.md)

AT commands for modems, WiFi and Bluetooth modules, written in C for the STM32 HAL.

It sends a command, waits for the answer you name and hands it to you. What the module sends by itself in between, an SMS, a call or a packet from the network, goes to a function of yours, and none of it is thrown away. It works with any module that answers in lines: SIM800, SIM7600, Quectel, ESP8266, ESP32, HC-05 and most others. The same library makes your STM32 a device that takes AT commands. It runs on any STM32 family, bare metal or with an RTOS. The functions begin with `atc_`.

---

## ✨ What you get

- One call for a command and its answer: `atc_command(&modem, "AT+CSQ", "OK", answer, sizeof(answer), 300)`
- An error that says what went wrong: no answer, the module's own ERROR with its reason, an answer that did not fit, or bytes that were lost
- Commands with data after a prompt, such as `AT+CIPSEND` and `AT+CMGS`, in one call as well. No other thread gets in between
- A table of the lines the module sends by itself, written the way its manual writes them: `"+CMTI:"`, `"+IPD,<id>,<len>:"`
- Raw data with any byte in it, zeros and `OK` included. A packet of 1460 bytes needs no memory of 1460
- **No malloc.** You give it one array, and it takes nothing else
- Reception by DMA, so the CPU does nothing for a byte, and a loop that is late loses nothing for as long as you choose. No DMA channel left? The UART's interrupt does it too
- The interrupt of a line that went quiet wakes your program when a message is there, so it can [sleep until then](#sleep-until-something-comes)
- [Raw bytes both ways](#raw-bytes-both-ways), for a module that turns into a wire: transparent mode, or a PPP of yours
- `atc_command_nb()` and `atc_process()` for programs that never wait
- Nothing is read or parsed in an interrupt, and your functions are never called from one
- One place to see every byte in both directions, for a log
- As many modules as you like, each with a handle of its own
- Small: about 3.6 KB of flash, and 136 bytes of RAM for each module besides your array
- Unit tested on every commit

It knows no module by name, so it has no `connect()` and no `send_sms()`: you write the commands from the module's manual. Nor has it a PPP, only the raw bytes that lwIP's needs. A module that ends its answers with nothing at all, as an HM-10 does, does not work with `atc_command()`.

---

## 📁 Layout

```
src/    atc.h, atc.c, atc_version.h
test/   host unit tests, run on a PC
```

Installed into a project, the code keeps its `src/` folder, with the README, changelog and licence files around it. There is no `test/`: the section below about the tests refers to this repository, not to an installed copy.

`atc_version.h` is for code that needs to know the version: `#if ATC_VERSION >= ATC_VERSION_OF(5, 0, 0)`, or `ATC_VERSION_STRING` to print it.

---

## ⚙️ Installing it

[libNIMA](https://github.com/nimaltd/libNIMA) copies the library into your project and adds it to your CMake, STM32CubeIDE, Keil, IAR or Makefile project for you. Your project file is backed up first.

Get it once per machine from [its releases page](https://github.com/nimaltd/libNIMA/releases/latest): the installer for Windows, macOS or Linux, which puts the `libnima` command on your PATH as well.

Then, from the root of your STM32 project:

```bash
libnima nimaltd/at-command
```

atc waits and locks through [osal](https://github.com/nimaltd/osal), so with an RTOS the wait sleeps and other threads run. libNIMA puts osal in first, and asks for its folder like any library. If another library already brought osal into your project, that copy is kept and nothing is asked.

### From a downloaded zip

Downloaded this repository with **Code**, **Download ZIP**? Give libNIMA the zip in place of `nimaltd/at-command`, with no need to unpack it:

```bash
libnima D:/Downloads/at-command-main.zip
```

Only the files the library needs are copied into your project, and the zip is left alone. An unpacked folder works the same way. On a machine with no internet, give it the osal zip as well, `libnima D:/Downloads/at-command-main.zip D:/Downloads/osal-main.zip`, so it does not try to fetch osal. [libNIMA's README](https://github.com/nimaltd/libNIMA#using-it) has every option, and how to install on a machine with no internet at all.

### Updating, and pinning a version

Run the same command again. Every file is replaced, and one you changed is saved to a `.bak` file first. osal is updated only when atc needs a newer one, and your `osal_config.h` is kept.

By default you get the newest code on `main`. To hold a project on one version, add `--ref` with a commit:

```bash
libnima nimaltd/at-command --ref bbae7be
```

### Or copy the files in by hand

1. Copy `src/atc.h` and `src/atc_version.h` into your project's `Core/Inc`
2. Copy `src/atc.c` into your project's `Core/Src`
3. Copy every header in the `src` folder of [osal](https://github.com/nimaltd/osal) into `Core/Inc`

### Or add the whole repository to a CMake build

If you keep this repository as a submodule rather than installing it:

```cmake
add_subdirectory(osal)     # atc needs it, and links it for you
add_subdirectory(at-command)
target_link_libraries(${CMAKE_PROJECT_NAME} nimaltd::atc)
```

`target_link_libraries` has no `PRIVATE` on purpose. CubeMX links your application without one, and CMake refuses to mix the two forms on one target.

The target is INTERFACE, the same kind `libnima` writes: the sources compile as part of your own target, so they find `main.h` and the HAL with your include paths and defines.

---

## 🔌 CubeMX

- **The UART**: Mode **Asynchronous**, at the module's baud rate, 8 bits, no parity
- **DMA Settings**, **Add**, the UART's **RX**: **Mode Circular**, data width **Byte**. Normal works too, but at the end of the memory the interrupt has to start it again within one byte, 87 us at 115200 baud. A family with a GPDMA, such as the H5 and U5, has it on the GPDMA's own page: a channel in **Standard Request Mode** is the simple way there, and works as Normal does
- **NVIC Settings**: enable the UART's **global interrupt**. The library needs it, with a DMA as well
- **RX** pin: **Pull-up**, so a module that is off sends no noise
- The UART's **TX** needs no DMA, as its interrupt sends. With one, in **Mode Normal**, the DMA does it, and then the DMA has to reach your text and data

**No DMA on the RX** works as well, and there is nothing to set for it: the library sees what the UART has. Each byte is then an interrupt, one every 87 us at 115200 baud, and no other interrupt may keep the CPU for longer than that. Above 230400 baud, use a DMA. On a family where the UART has a **Fifo Mode**, leave it on **Disable** without a DMA, or the last bytes of a message stay in it.

In `main()`, `MX_DMA_Init()` has to come before the UART's init. You set the order in **Project Manager**, **Advanced Settings**.

On an F7 or H7 with the data cache on, the DMA and the CPU can see different copies of the memory. Keep the array you give `atc_init()` where the cache does not reach, or turn the cache off, and give the TX no DMA. On an H7, DMA1 and DMA2 cannot reach the DTCM RAM at `0x20000000`, so keep the array in AXI SRAM at `0x24000000` or higher.

The UART belongs to the library. Nothing else may send or receive on it, `printf()` included.

---

## 🚀 Getting started

```c
#include "atc.h"

static atc_t   modem;
static uint8_t memory[1024];

static void on_sms(atc_t *handle, const atc_message_t *message)
{
    /* message->line is +CMTI: "SM",3 */
}

static const atc_event_t events[] = {
    { "+CMTI:", on_sms },
    { NULL, NULL },
};

int main(void)
{
    char answer[64];

    /* ... HAL init, MX_GPIO_Init(), MX_DMA_Init(), MX_USART1_UART_Init() ... */

    atc_init(&modem, &huart1, memory, sizeof(memory));
    atc_set_events(&modem, events);

    /* The module repeats every command until it is told not to. */
    atc_command(&modem, "ATE0", "OK", NULL, 0, 300);

    while (1)
    {
        if (atc_command(&modem, "AT+CSQ", "OK", answer, sizeof(answer), 300) == ATC_ERR_NONE)
        {
            /* answer is +CSQ: 27,99 */
        }

        /* Reads what came by itself, and calls on_sms(). */
        atc_process(&modem);
    }
}
```

And in a user code section of the same file, the callback of the UART:

```c
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart == &huart1)
    {
        atc_irq(&modem, Size);
    }
}
```

The HAL calls it when the memory is half full, when it is full, and when the line went quiet, which is the end of a message. `atc_irq()` keeps the receiver going, and reads nothing. **Without it, bytes are lost.**

The table ends with `{ NULL, NULL }`, so there is no size to give. Forget that row, and the library reads on behind the table.

### What to expect

The third argument is the line that ends the command. `answer` gets every line that came until then, with a `\n` between two. The `OK` itself is left out.

A module that says `ERROR`, `+CME ERROR:`, `+CMS ERROR:` or `busy p...` ends the command at once with `ATC_ERR_ERROR`, and the line is in `answer`. So the time you give is only for a module that says nothing. Take it from the manual: 300 ms for most commands, and up to 180 s for the ones that ask the network.

After a `|` come other lines that end it, as `ATC_ERR_ERROR`:

```c
atc_command(&modem, "AT+CIPSTART=\"TCP\",\"nimaltd.com\",\"80\"", "CONNECT OK|CONNECT FAIL",
            answer, sizeof(answer), 75000);
```

Many commands say `OK` first and the real result seconds later. Expect the result:

| Module | Command | What to expect |
|---|---|---|
| All | Most of them | `"OK"` |
| All | `AT+CMGS=...`, with the text as [data](#data-after-a-prompt) | `"+CMGS:"` |
| All | `ATD...;` | `"OK\|NO CARRIER\|BUSY\|NO ANSWER"` |
| SIM7600 | `AT+CIPOPEN=0,"TCP",...` | `"+CIPOPEN: 0,0\|+CIPOPEN:"` |
| SIM7600 | `AT+CIPSEND=0,5`, with data | `"+CIPSEND:"` |
| SIM800 | `AT+CIPSTART=...` | `"CONNECT OK\|CONNECT FAIL"` |
| SIM800 | `AT+CIPSEND=5`, with data | `"SEND OK\|SEND FAIL"` |
| SIM800 | `AT+CIPSHUT` | `"SHUT OK"` |
| SIM800 | `AT+CIFSR`, which answers with an address and no `OK` | `"<a>.<b>.<c>.<d>"` |
| Quectel | `AT+QIOPEN=...` | `"+QIOPEN: 0,0\|+QIOPEN:"` |
| ESP8266, ESP32 | `AT+CWJAP=...` | `"OK\|FAIL"` |
| ESP8266, ESP32 | `AT+CIPSEND=5`, with data | `"SEND OK\|SEND FAIL"` |

A line that begins with a sign, such as `+CIPOPEN:`, needs an `OK` too, and the two may come in either order: a SIM7600 sends the `OK` first for TCP and last for UDP. A line that begins with a letter or a digit, such as `SEND OK`, ends the command alone.

With `NULL` as the command it only waits, for a module that starts up:

```c
atc_command(&modem, NULL, "RDY", NULL, 0, 10000);
```

### How a pattern is written

The same way for what you expect and for the table of events:

| Pattern | Fits |
|---|---|
| `"RING"`, ending in a letter or a digit | This line and no other: not `RINGING` |
| `"+CMTI:"`, ending in anything else | Every line that begins so |
| `"<id>, CLOSED"`, a name in `< >` | Any text in its place. The name is for you: `<id>` and `<n>` are the same |
| `"+IPD,<len>:"`, the name `<len>` | A number, and as many raw bytes follow. Only for the table |

### Data after a prompt

`atc_command_data()` sends the command, waits until the module asks, and sends the bytes. It knows the prompts `>`, `@`, `CONNECT` and `DOWNLOAD`:

```c
/* A TCP packet on a SIM7600. */
atc_command_data(&modem, "AT+CIPSEND=0,5", data, 5, "+CIPSEND:", answer, sizeof(answer), 5000);

/* An SMS. It ends with Ctrl+Z, which is 0x1A. */
atc_command(&modem, "AT+CMGF=1", "OK", NULL, 0, 300);
atc_command_data(&modem, "AT+CMGS=\"+123456789\"", "Hello\x1A", 6, "+CMGS:", NULL, 0, 120000);
```

What you expect here is a line after the data. An `OK` before the prompt is passed over, so for an ESP the end is `SEND OK`.

### Lines the module sends by itself

Give each its row in the table, and the first row that fits gets the line. `atc_process()` calls your functions, and so does a command that waits: nothing is thrown away because a command runs.

A line with the name of the running command is its answer. `+CREG: 0,1` after `AT+CREG?` goes to `answer`, and at any other time to the row `"+CREG:"`. A row that says more than the name, such as `"+CIPRXGET: 1,"`, gets its line always.

Keep a function short, and start no command in it: it gets `ATC_ERR_BUSY`. Set a flag, and let the main loop do it:

```c
static bool sms_came;

static void on_sms(atc_t *handle, const atc_message_t *message)
{
    sms_came = true;
}
```

`message->line` is gone once the function returns, so copy what you keep. Its numbers are for `sscanf()` or `strtoul()`.

### Data from the network

It comes raw after a line that says how much. Write that line as a pattern with `<len>`, and the bytes go to your function, never into an answer:

```c
static uint8_t  packet[1500];
static uint32_t packet_len;

static void on_data(atc_t *handle, const atc_message_t *message)
{
    /* One packet comes in pieces: offset bytes before this one, left bytes after it. */
    if ((message->offset + message->len + message->left) <= sizeof(packet))
    {
        memcpy(&packet[message->offset], message->data, message->len);

        if (message->left == 0)
        {
            packet_len = message->offset + message->len;
        }
    }
}

static const atc_event_t events[] = {
    { "+IPD,<len>:", on_data },
    { NULL, NULL },
};
```

| Module | It sends | Pattern |
|---|---|---|
| ESP8266, ESP32 | `+IPD,5:` | `"+IPD,<len>:"` |
| The same with `AT+CIPMUX=1` | `+IPD,0,5:` | `"+IPD,<id>,<len>:"` |
| The same, after `AT+CIPRECVDATA=...` | `+CIPRECVDATA:5,` | `"+CIPRECVDATA:<len>,"` |
| SIM7500, SIM7600 | `+IPD5`, then the bytes on the next line | `"+IPD<len>"` |
| The same, after `AT+CIPRXGET=2,...` | `+CIPRXGET: 2,1,5,0` | `"+CIPRXGET: 2,<id>,<len>,<rest>"` |
| SIM800 with `AT+CIPHEAD=1` | `+IPD,5:` | `"+IPD,<len>:"` |
| SIM800 with `AT+CIPMUX=1` | `+RECEIVE,0,5` | `"+RECEIVE,<id>,<len>"`, or with `:<rest>` behind it if yours sends a `:` |
| Quectel | `+QIURC: "recv",0,5` | `"+QIURC: \"recv\",<id>,<len>"` |

A SIM800 sends data with nothing in front of it as it ships. Turn `AT+CIPHEAD=1` on, or nobody can tell it from the rest.

### How much memory

One array for each module, 64 bytes at least. The library uses no malloc, so what it takes is in your map file at build time, and it cannot run out later.

Half of the array receives. It is how long your loop may stay away without losing a byte. The other half holds one line, so it is also the longest line there can be:

| Array | At 115200 baud the loop may be late by | Longest line |
|---|---|---|
| 256 | 11 ms | 127 |
| 512 | 22 ms | 255 |
| 1024 | 44 ms | 511 |
| 2048 | 88 ms | 1023 |

At 9600 baud it is twelve times as long. `atc_command()` reads while it waits, so only your own code counts. When bytes were lost all the same, `modem.data.lost` counts it, and a command that ran at the time ends with `ATC_ERR_LOST`.

### Sleep until something comes

`HAL_UARTEx_RxEventCallback()` comes when a message is over, so it is the place to wake up from. With an RTOS, give the thread a flag there:

```c
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart == &huart1)
    {
        atc_irq(&modem, Size);
        osThreadFlagsSet(modemTaskHandle, 1);
    }
}

void StartModemTask(void *argument)
{
    /* ... atc_init() and atc_set_events() ... */

    while (1)
    {
        osThreadFlagsWait(1, osFlagsWaitAny, osWaitForever);
        atc_process(&modem);
    }
}
```

Now the callback calls the RTOS, so the priority of the UART's interrupt and of its DMA has to be one FreeRTOS allows, 5 or a higher number as CubeMX sets it up.

Bare metal, `__WFI()` at the end of the main loop does it. The CPU sleeps there until the next interrupt.

- A message longer than half of the receiving memory wakes it more than once, so nothing is written over while it sleeps
- `atc_command()` needs none of this. It waits by itself
- After `atc_command_nb()`, wake up every few milliseconds as well, with `10` in place of `osWaitForever`. Only `atc_process()` sees that the time is over

This is for Sleep mode, where the UART goes on. In Stop mode it does not hear anything: see [Stop mode, and another baud rate](#stop-mode-and-another-baud-rate).

### Without waiting

`atc_command()` waits for the answer, and that can be a minute. When your loop has other things to do, start it as a job and ask on every turn:

```c
atc_err_t err = atc_process(&modem);

if (err != ATC_ERR_BUSY)
{
    if (err == ATC_ERR_NONE)
    {
        /* answer has what the last one brought. */
    }

    /* The next one. */
    atc_command_nb(&modem, "AT+CSQ", "OK", answer, sizeof(answer), 300);
}
```

- `atc_command_nb()` and `atc_command_data_nb()` return `ATC_ERR_NONE` once the command is on its way, or at once what is wrong. `ATC_ERR_BUSY` means that another one runs, and nothing happened
- `atc_process()` moves it on. It returns `ATC_ERR_BUSY` while it runs, then how it ended. Asked again, it says the same until the next one
- Command, data, expected line and `answer` have to stay where they are until it has ended
- The module's time begins when `atc_process()` has seen the command go, so a slow loop takes nothing from it

### A device that takes AT commands

Your STM32 can be the module. The table is the same, and `atc_write()` answers:

```c
static void on_led(atc_t *handle, const atc_message_t *message)
{
    bool on = (strcmp(message->line, "AT+LED=1") == 0);

    HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
    atc_write(handle, "\r\nOK\r\n");
}

static void on_unknown(atc_t *handle, const atc_message_t *message)
{
    atc_write(handle, "\r\nERROR\r\n");
}

static const atc_event_t commands[] = {
    { "AT+LED=<state>", on_led },
    { "<any>", on_unknown },
    { NULL, NULL },
};
```

Call `atc_process()` in the main loop, and nothing more. A line may end with `\r`, `\n` or both.

`atc_write()` sends its text as it is, with no line end of its own, and returns once it is out. It is also the way to send a single Ctrl+Z. `atc_write_data()` does the same for bytes, zeros included.

### Raw bytes both ways

In transparent mode a module is no more than a wire. What you send goes to the other side as it is, and what comes from there comes with nothing in front of it. `atc_raw()` gives every byte to one function:

```c
static void on_byte(atc_t *handle, const atc_message_t *message)
{
    /* message->len bytes at message->data, just as they came. */
}

void talk(void)
{
    if (atc_command(&modem, "AT+CIPSEND", ">", NULL, 0, 1000) == ATC_ERR_NONE)
    {
        atc_raw(&modem, on_byte);
        atc_write_data(&modem, data, sizeof(data));

        /* ... atc_process() in the loop calls on_byte() ... */

        /* Back to AT commands. The module wants a quiet second before and after it. */
        HAL_Delay(1000);
        atc_write(&modem, "+++");
        HAL_Delay(1000);
        atc_raw(&modem, NULL);
    }
}
```

Bytes right behind the `CONNECT` or the `>` are not lost. They wait for `atc_raw()`. Until `atc_raw(&modem, NULL)` a command gets `ATC_ERR_BUSY`, as its answer would go to your function, and the table of events rests.

| Module | Into it | What to expect |
|---|---|---|
| ESP8266, ESP32 | `AT+CIPMODE=1` and a connection, then `AT+CIPSEND` | `">"` |
| SIM7600 | `AT+CIPMODE=1`, then `AT+CIPOPEN=0,"TCP",...` | `"CONNECT<rate>"` |
| SIM800 | `AT+CIPMODE=1`, then `AT+CIPSTART=...` | `"CONNECT"` |
| Quectel | `AT+QIOPEN=...` with access mode 2 | `"CONNECT"` |
| Any modem, for PPP | `ATD*99#` | `"CONNECT<rate>"` |
| HC-05 with its KEY pin low | Nothing, it is a wire from the start | |

For PPP, `on_byte()` gives the bytes to lwIP's `pppos_input()`, and the output function of `pppos_create()` calls `atc_write_data()`.

### See what goes on

Write this function, and it gets every byte that goes out and comes in:

```c
void atc_trace_cb(atc_t *handle, bool sent, const uint8_t *data, uint16_t len)
{
    HAL_UART_Transmit(&huart2, data, len, 100);
}
```

It is called from the main loop or the thread, never from an interrupt. What it takes is time your loop is away, so give the log a UART at least as fast as the module's, or a larger array.

### Stop mode, and another baud rate

`atc_stop()` ends the reception, and `atc_start()` begins it again. In between you may stop the STM32 or set up the UART anew:

```c
atc_command(&modem, "AT+IPR=921600", "OK", NULL, 0, 300);
atc_stop(&modem);
huart1.Init.BaudRate = 921600;
HAL_UART_Init(&huart1);
atc_start(&modem);
```

### With an RTOS

Set `OSAL_RTOS` in your `osal_config.h`:

| Value | For |
|---|---|
| `OSAL_RTOS_NONE` | Bare metal, no RTOS |
| `OSAL_RTOS_CMSIS_V1` | FreeRTOS through CMSIS-RTOS v1, `cmsis_os.h` |
| `OSAL_RTOS_CMSIS_V2` | FreeRTOS through CMSIS-RTOS v2, `cmsis_os2.h` |
| `OSAL_RTOS_THREADX` | ThreadX, `tx_api.h` |

`atc_command()` then sleeps while it waits, and other threads run. Any number of threads may call it, and they take turns. One thread calls `atc_process()` for what comes by itself, every few milliseconds. Your functions are called from that thread, or from the one that waits for a command.

A command from `atc_command_nb()` belongs to the thread that started it. While it runs, the others get `ATC_ERR_BUSY`.

`atc_irq()` uses nothing of the RTOS, so the UART's interrupt and the DMA's may have any priority, as long as you call nothing of the RTOS there yourself.

Start the RTOS first. With one set, call every other function from a thread, `atc_init()` included, and never from `main()` before the kernel starts.

---

## 🧰 API

| Function | What it does |
|---|---|
| `atc_err_t atc_init(atc_t *handle, UART_HandleTypeDef *huart, uint8_t *memory, uint16_t size)` | Set up a module, and receive into `memory` |
| `atc_err_t atc_stop(atc_t *handle)`, `atc_err_t atc_start(atc_t *handle)` | Stop to receive, and receive again |
| `void atc_set_events(atc_t *handle, const atc_event_t *events)` | Who gets the lines that come by themselves. Right after `atc_init()` |
| `void atc_irq(atc_t *handle, uint16_t size)` | From `HAL_UARTEx_RxEventCallback()` |
| `atc_err_t atc_command(atc_t *handle, const char *command, const char *expect, char *answer, size_t size, uint32_t timeout_ms)` | Send a command, and wait for its answer |
| `atc_err_t atc_command_data(atc_t *handle, const char *command, const void *data, uint16_t len, const char *expect, char *answer, size_t size, uint32_t timeout_ms)` | The same, with bytes after the prompt |
| `atc_err_t atc_command_nb(...)`, `atc_err_t atc_command_data_nb(...)` | The same as a job. Return at once |
| `atc_err_t atc_process(atc_t *handle)` | Read, call your functions, move the job on, and say how it goes |
| `atc_err_t atc_write(atc_t *handle, const char *text)` | Send text as it is |
| `atc_err_t atc_write_data(atc_t *handle, const void *data, uint16_t len)` | Send bytes as they are |
| `atc_err_t atc_raw(atc_t *handle, atc_handler_t handler)` | Give every byte that comes to one function. `NULL` to read lines again |
| `void atc_trace_cb(atc_t *handle, bool sent, const uint8_t *data, uint16_t len)` | Yours to write: every byte in both directions |

| Error | Means |
|---|---|
| `ATC_ERR_NONE` | Done, or started. It is 0 |
| `ATC_ERR_INVALID` | A handle that is not set up or is stopped, less than 64 bytes of memory, or an empty command |
| `ATC_ERR_BUSY` | A command runs, `atc_raw()` is on, or the call came from one of your functions for a line |
| `ATC_ERR_UART` | The command did not go out |
| `ATC_ERR_TIMEOUT` | What you expect did not come. `answer` has what did |
| `ATC_ERR_ERROR` | The module said `ERROR`, or a line you named after a `\|`. `answer` has it |
| `ATC_ERR_SIZE` | It worked, but `answer` is too small and has only the beginning. Or a line was longer than its half of the memory, and is cut |
| `ATC_ERR_LOST` | Bytes were lost while the command ran, so do not trust `answer` |
| `ATC_ERR_MUTEX` | The RTOS could not create the mutex, usually a heap that is too small, or refused it, as from an interrupt |

Only `atc_irq()` may be called from an interrupt.

A `NULL` pointer is a bug in the calling code, so it is not returned as an error: `assert_param()` stops at it, the way the HAL does. That needs **Enable Full Assert** in CubeMX (Project Manager, Code Generator), which defines `USE_FULL_ASSERT`. Turn it on while developing, and a `NULL` lands in `assert_failed()` with the file and line. Without it, nothing checks.

---

## 🧪 Running the tests

The tests run on your PC, not on hardware. They have a UART with its interrupts and its DMA, a modem and a clock that moves by the microsecond. The modem answers as the manuals of the SIM800, SIM7600, BG96 and ESP32 say. Its raw data has `OK`, `ERROR` and `>` in it, and is cut in two at every place there is. The loop comes too late by any number of bytes, and then every line is either whole or counted as lost. All of it runs six times: with a DMA that sends and without, with one that receives in Circular mode, one in Normal and none, with an RTOS and bare metal. And all of that twice, as the HAL tells of a full memory in one way today and did in another before. You need cmake and any C compiler, nothing else: [Unity](https://github.com/ThrowTheSwitch/Unity) is vendored into `test/unity/`, so there is nothing to install.

One command does everything:

```bash
python test/run_tests.py
```

It configures, builds and runs the suite, then tells you plainly whether it passed. The RTOS is osal's, which has its own tests. Add `--clean` to start from an empty build folder.

If you prefer doing it by hand:

```bash
cmake -S test -B test/build
cmake --build test/build
ctest --test-dir test/build --output-on-failure
```

---

## ⬆️ Coming from version 4

Version 4 is kept as the release [4.3.0](https://github.com/nimaltd/at-command/releases/tag/4.3.0), for a project that stays on it. The CubeMX pack and [this video](https://www.youtube.com/watch?v=Wz_oWqmAEo8) are about version 4 too.

| Was | Is now |
|---|---|
| `atc.h`, `atc.c` at the top, `NimaLTD.I-CUBE-ATC_conf.h` | `src/atc.h`, `src/atc.c`, and no configuration file |
| The CubeMX pack | libNIMA, or the files by hand |
| DMA on RX in Normal mode, and on TX | The same works. Circular is better on RX, and neither is a must |
| `ATC_HandleTypeDef hAtc` | `atc_t modem` |
| `ATC_Init(&hAtc, &huart1, 256, "Name")`, memory from malloc | `atc_init(&modem, &huart1, memory, sizeof(memory))`, memory of yours |
| `ATC_DeInit()` | `atc_stop()`, and `atc_start()` to go on |
| `ATC_IdleLineCallback(&hAtc, Size)` in `HAL_UARTEx_RxEventCallback()` | `atc_irq(&modem, Size)` in the same place |
| `ATC_Loop(&hAtc)` | `atc_process(&modem)` |
| `ATC_SendReceive(&hAtc, "AT\r\n", 100, &resp, 300, 2, "OK", "ERROR")` returning 1 or 2 | `atc_command(&modem, "AT", "OK", answer, sizeof(answer), 300)`. No line end in the command, and ERROR is known |
| The number of the answer that came | `ATC_ERR_NONE` for the first, `ATC_ERR_ERROR` for the ones after a `\|`. `answer` says which |
| `ATC_Send(&hAtc, "AT+X=%d\r\n", 100, n)` | `snprintf()` first, then `atc_command()`, or `atc_write()` with no answer to wait for |
| `ATC_Receive()` | `atc_command()` with `NULL` as the command |
| Sending the data after `>` with a second call | `atc_command_data()` |
| `ATC_SetEvents()` with `{ NULL, NULL }` at the end | `atc_set_events()`, with the same last row |
| `ATC_SetCommands()`, a handler that fills `response` | The same table as the events. The handler calls `atc_write()` |
| `ATC_DEBUG` | `atc_trace_cb()` |
| `ATC_RTOS` | `OSAL_RTOS` in `osal_config.h` |
| `true` when it worked | `ATC_ERR_NONE`, which is 0. So check for it by name |

The [changelog](CHANGELOG.md) lists what is fixed.

---

## 🛠️ Troubleshooting

**`HAL_UARTEx_ReceiveToIdle_DMA` is not known to the compiler.** The HAL is too old. Update the firmware package in CubeMX, and generate the project again.

**`ATC_ERR_INVALID` from `atc_init()`.** It comes before `MX_USART1_UART_Init()`, or the DMA on the UART's TX is not in Normal mode.

**Always `ATC_ERR_UART`.** The UART's global interrupt is off in **NVIC Settings**, or something else sends on the same UART.

**Always `ATC_ERR_TIMEOUT`, and `answer` is empty.** Write an `atc_trace_cb()` and look. Nothing comes in: TX and RX swapped, no common ground, a module that is not on yet, or `MX_DMA_Init()` after the UART's init. Garbage comes in: the baud rate. On an H7, the array in DTCM RAM.

**`ATC_ERR_TIMEOUT`, but `answer` has the right line.** The line you expect is written another way. A line with a sign in front needs an `OK` as well: when the module sends none, begin the pattern with a name, such as `"<x>CIFSR:"`.

**The command itself is in `answer`.** Only what was typed as data, such as the text of an SMS: `ATE0` turns the echo off. The command's own echo is taken out for you.

**An answer that belongs to the command before.** That one ended with `ATC_ERR_TIMEOUT`, and its answer came later. Give it the time the manual says.

**`modem.data.lost` counts up.** The loop stays away for too long: a larger array, or `atc_process()` more often. When it counts with every message, `HAL_UARTEx_RxEventCallback()` does not call `atc_irq()`.

## 🤝 Contributing

Bug reports and pull requests are welcome. See [CONTRIBUTING.md](CONTRIBUTING.md) for the style rules and how to run the tests. Nothing to sign, just open a pull request.

---

## 💖 Support

I write these libraries in my own time and give them away, because good tools should be easy to get. If this one saved you an afternoon, there are two things that genuinely help:

**⭐ Star the repo.** It costs you one click, it helps other engineers find the library, and it is the main reason I keep going.

**☕ [Buy me a coffee on Ko-fi](https://ko-fi.com/nimaltd).** Any amount is a real motivation to keep writing, documenting and maintaining this work.

[![GitHub](https://img.shields.io/badge/GitHub-Follow-black?style=for-the-badge&logo=github)](https://github.com/NimaLTD)
[![YouTube](https://img.shields.io/badge/YouTube-Subscribe-red?style=for-the-badge&logo=youtube)](https://youtube.com/@nimaltd)
[![Instagram](https://img.shields.io/badge/Instagram-Follow-purple?style=for-the-badge&logo=instagram)](https://instagram.com/github.nimaltd)
[![LinkedIn](https://img.shields.io/badge/LinkedIn-Connect-blue?style=for-the-badge&logo=linkedin)](https://linkedin.com/in/nimaltd)
[![Email](https://img.shields.io/badge/Email-Contact-red?style=for-the-badge&logo=gmail)](mailto:nima.askari@gmail.com)
[![Ko-fi](https://img.shields.io/badge/Ko--fi-Support-orange?style=for-the-badge&logo=ko-fi)](https://ko-fi.com/nimaltd)

---

## 📜 License

Apache License 2.0. See [LICENSE.md](LICENSE.md).

You are free to use this in commercial and closed source products. What the license asks in return is that you keep the copyright notice and pass along the [NOTICE](NOTICE) file, so the credit travels with the code.

The test folder vendors [Unity](https://github.com/ThrowTheSwitch/Unity) under its own MIT license, kept in [test/unity/LICENSE.txt](test/unity/LICENSE.txt). It is only used for testing and is not part of what you flash to a device.

/**
 * @file        test_atc.c
 * @brief       Host tests of atc, with a UART, its DMA and a modem played on the PC.
 *
 * @author      Nima Askari (NimaLTD)
 * @website     https://nimaltd.com
 * @email       nima.askari@gmail.com
 * @github      https://www.github.com/nimaltd
 *
 * @copyright   (c) 2026 Nima Askari (NimaLTD)
 *              SPDX-License-Identifier: Apache-2.0
 *              See LICENSE.md in the project root for the full license text.
 */

/*
 * ****************************************************************************************************
 * Includes
 * ****************************************************************************************************
*/

#include <setjmp.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "atc.h"
#include "unity.h"

/*
 * ****************************************************************************************************
 * Macros
 * ****************************************************************************************************
*/

/* One character at 115200 baud, in microseconds. */
#define CHAR_US             87U

#define MEMORY              256U
#define RING                (MEMORY / 2U)
#define COUNT(array)        (sizeof(array) / sizeof((array)[0]))

/* An answer that has to come soon. */
#define SOON                300U

/*
 * ****************************************************************************************************
 * Types
 * ****************************************************************************************************
*/

/* What the modem says to a command. */
typedef struct
{
    const char *command; /* Without its end.                                      */
    const char *reply;   /* What it sends once it has the command.                */
    uint16_t   data;     /* The bytes it takes after that, 0 for none.            */
    const char *after;   /* What it sends once it has them.                       */

} exchange_t;

/*
 * ****************************************************************************************************
 * Global variables
 * ****************************************************************************************************
*/

static atc_t              modem;
static UART_HandleTypeDef uart;
static DMA_HandleTypeDef  dma_tx;
static DMA_HandleTypeDef  dma_rx;
static uint8_t            memory[MEMORY];

/* The kind of build that is played: bit 0 a DMA that sends, and above it how it receives. An RTOS
   runs in half of them. */
static uint32_t config;

/* The clock, in microseconds, and the tick it began with. */
static uint64_t now;
static uint32_t tick_base;
static uint32_t primask;
static bool     in_isr;

/* The sender. */
static const uint8_t     *tx_data;
static uint16_t          tx_size;
static uint16_t          tx_done;
static uint64_t          tx_start;
static bool              tx_stuck;
static uint32_t          tx_refused; /* Which one is, 1 for the next. 0 for none. */
static uint32_t          tx_aborts;

/* The receiver. */
static uint8_t  *rx_data;
static bool     rx_half;             /* These interrupts wait to be served. */
static bool     rx_full;
static bool     rx_idle;
static bool     rx_ready;            /* A byte waits for its interrupt.     */
static bool     rx_overrun;          /* The next one came before that.      */
static uint8_t  rx_byte;
static uint64_t rx_quiet_at;         /* When the line counts as idle.       */
static bool     rx_refused;
static bool     rx_irq;              /* The application has the call.       */
static bool     dma_first;           /* Of two that wait, the DMA's is it.  */
static uint32_t woken;               /* How often the application was.      */
static bool     locked;              /* The HAL begins to send.             */
static bool     parity_it;
static bool     error_it;
static uint32_t aborts;

/* What is on its way from the modem. */
static uint8_t  coming[400000];
static uint64_t coming_at[400000];
static bool     coming_noisy[400000];
static uint32_t coming_in;
static uint32_t coming_out;

/* The modem. */
static const exchange_t *script;
static size_t           script_count;
static uint32_t         latency;     /* Microseconds until it answers.    */
static bool             echo;
static char             heard[4000]; /* The line it is being told.        */
static uint32_t         heard_len;
static uint16_t         wanted;      /* Bytes of data it still waits for. */
static const char       *wanted_after;
static uint8_t          sent[100000]; /* All that was on the wire to it.  */
static uint32_t         sent_len;

/* What atc_trace_cb() was told. */
static uint8_t  traced_out[100000];
static uint32_t traced_out_len;
static uint8_t  traced_in[400000];
static uint32_t traced_in_len;

/* What the handlers were given: the lines, and the bytes in < >. */
static char     events[400000];
static uint32_t events_len;
static char     raw[4000];           /* What on_raw() was given. */
static uint32_t raw_len;
static uint32_t handler_us;          /* How long one takes. */
static void     (*in_handler)(void);

/* The RTOS. */
static bool       has_rtos;
static bool       mutex_made;
static bool       mutex_held;
static osal_err_t create_answer;
static osal_err_t lock_answer;
static uint32_t   pauses;
static void       (*other_thread)(void);
static void       (*on_lock)(void);  /* What happened while a call waited for the mutex. */
static bool       write_begins;      /* Another thread does, right when a command ends.  */

static jmp_buf  assert_jump;
static bool     assert_expected;
static uint32_t seed;
static char     answer[4000];

/*
 * ****************************************************************************************************
 * The CPU
 * ****************************************************************************************************
*/

static void deliver(void);

void assert_failed(uint8_t *file, uint32_t line)
{
    (void)file;
    (void)line;

    if (!assert_expected)
    {
        TEST_FAIL_MESSAGE("assert_param failed");
    }

    longjmp(assert_jump, 1);
}

/* Time goes on, from one thing that happens to the next. */
static void spend(uint64_t us)
{
    uint64_t until = now + us;

    while (now < until)
    {
        uint64_t next = until;

        if ((coming_out < coming_in) && (coming_at[coming_out] < next))
        {
            next = coming_at[coming_out];
        }

        if ((tx_data != NULL) && !tx_stuck && ((tx_start + ((tx_done + 1ULL) * CHAR_US)) < next))
        {
            next = tx_start + ((tx_done + 1ULL) * CHAR_US);
        }

        if (rx_quiet_at < next)
        {
            next = rx_quiet_at;
        }

        now = (next > now) ? next : now;
        deliver();
    }
}

uint32_t HAL_GetTick(void)
{
    spend(1U);

    return tick_base + (uint32_t)(now / 1000U);
}

uint32_t __get_PRIMASK(void)
{
    return primask;
}

void __set_PRIMASK(uint32_t priMask)
{
    TEST_ASSERT_EQUAL_UINT32(1U, primask);
    primask = priMask;
    deliver();
}

void __disable_irq(void)
{
    primask = 1U;
}

/*
 * ****************************************************************************************************
 * The RTOS
 * ****************************************************************************************************
*/

void osal_pause(void)
{
    TEST_ASSERT_EQUAL_UINT32(0U, primask);
    pauses++;

    /* To the next tick, or one turn of a loop. */
    spend(has_rtos ? (1000U - (now % 1000U)) : 20U);

    if (other_thread != NULL)
    {
        other_thread();
    }
}

osal_err_t osal_mutex_create(osal_mutex_t *mutex)
{
    TEST_ASSERT_EQUAL_PTR(&modem.priv.mutex, mutex);
    mutex_made = (create_answer == OSAL_ERR_NONE);

    return create_answer;
}

osal_err_t osal_mutex_lock(osal_mutex_t *mutex, uint32_t timeout_ms)
{
    TEST_ASSERT_EQUAL_PTR(&modem.priv.mutex, mutex);
    TEST_ASSERT_EQUAL_HEX32(HAL_MAX_DELAY, timeout_ms);
    TEST_ASSERT_TRUE(mutex_made);
    TEST_ASSERT_FALSE(mutex_held);
    mutex_held = (lock_answer == OSAL_ERR_NONE);

    if (on_lock != NULL)
    {
        on_lock();
    }

    return lock_answer;
}

void osal_mutex_unlock(osal_mutex_t *mutex)
{
    TEST_ASSERT_EQUAL_PTR(&modem.priv.mutex, mutex);
    TEST_ASSERT_TRUE(mutex_held);
    mutex_held = false;
}

/* The other thread has the transmitter from here on, and sleeps until its text is out. */
void atc_test_hook(void)
{
    if (write_begins)
    {
        TEST_ASSERT_EQUAL_UINT8(0U, modem.priv.step);
        modem.priv.step = 1U;
    }
}

/*
 * ****************************************************************************************************
 * The modem
 * ****************************************************************************************************
*/

static void say_byte(uint8_t byte, uint32_t delay_us)
{
    uint64_t at = now + delay_us;

    if ((coming_out < coming_in) && (coming_at[coming_in - 1U] > at))
    {
        at = coming_at[coming_in - 1U];
    }

    TEST_ASSERT_TRUE(coming_in < COUNT(coming));
    coming[coming_in]       = byte;
    coming_at[coming_in]    = at + CHAR_US;
    coming_noisy[coming_in] = false;
    coming_in++;
}

static void say_bytes(const void *data, size_t len)
{
    for (size_t i = 0U; i < len; i++)
    {
        say_byte(((const uint8_t *)data)[i], 0U);
    }
}

static void say(const char *text)
{
    say_bytes(text, strlen(text));
}

static void say_later(uint32_t delay_us, const char *text)
{
    for (; *text != '\0'; text++)
    {
        say_byte((uint8_t)*text, delay_us);
    }
}

/* The modem has a whole line. */
static void obey(void)
{
    heard[heard_len - 2U] = '\0';
    heard_len             = 0U;

    for (size_t i = 0U; i < script_count; i++)
    {
        if (strcmp(script[i].command, heard) == 0)
        {
            say_later(latency, script[i].reply);
            wanted       = script[i].data;
            wanted_after = script[i].after;
            break;
        }
    }
}

/* One byte has come to the modem. */
static void hear(uint8_t byte)
{
    sent[sent_len++] = byte;

    if (wanted > 0U)
    {
        wanted--;

        if (wanted == 0U)
        {
            say_later(latency, wanted_after);
        }
    }
    else
    {
        if (echo)
        {
            say_byte(byte, 0U);
        }

        heard_len          = (heard_len < sizeof(heard)) ? heard_len : 0U;
        heard[heard_len++] = (char)byte;

        if ((heard_len >= 2U) && (heard[heard_len - 2U] == '\r') && (heard[heard_len - 1U] == '\n'))
        {
            obey();
        }
    }
}

/*
 * ****************************************************************************************************
 * The UART and its DMA
 * ****************************************************************************************************
*/

/* The three ways to receive. */
static bool by_interrupt(void)
{
    return (uart.hdmarx == NULL);
}

static bool goes_round(void)
{
    return !by_interrupt() && (dma_rx.Init.Mode == DMA_CIRCULAR);
}

/* HAL_UARTEx_RxEventCallback() of the application, with what the HAL tells it. */
static void rx_event(uint32_t type, uint32_t size)
{
#ifdef OLD_HAL
    (void)type;
#else
    uart.RxEventType = type;
#endif

    if (rx_irq)
    {
        atc_irq(&modem, (uint16_t)size);
        woken++;
    }
}

/* What the HAL calls the three. The old one has no names to go with them. */
#ifdef OLD_HAL
#define EVENT_FULL  0U
#define EVENT_HALF  1U
#define EVENT_IDLE  2U
#else
#define EVENT_FULL  HAL_UART_RXEVENT_TC
#define EVENT_HALF  HAL_UART_RXEVENT_HT
#define EVENT_IDLE  HAL_UART_RXEVENT_IDLE
#endif

/* One byte has come to the STM32. A DMA needs no interrupt for it. */
static void receive(uint8_t byte, bool noisy)
{
    if (uart.RxState != HAL_UART_STATE_BUSY_RX)
    {
        /* Nobody takes it. */
    }
    else if (by_interrupt())
    {
        /* Noise is stored as any other byte. */
        rx_overrun = rx_ready;
        rx_byte    = rx_ready ? rx_byte : byte;
        rx_ready   = true;
    }
    else if (noisy)
    {
        /* The UART keeps it back. With the interrupt on, the HAL gives up. */
        if (error_it || parity_it)
        {
            uart.RxState = HAL_UART_STATE_READY;
        }
    }
    else if (dma_rx.Counter > 0U)
    {
        rx_data[uart.RxXferSize - dma_rx.Counter] = byte;
        dma_rx.Counter--;
        rx_half = rx_half || (dma_rx.Counter == ((uart.RxXferSize + 1U) / 2U));

        if (dma_rx.Counter == 0U)
        {
            rx_full        = true;
            dma_rx.Counter = goes_round() ? uart.RxXferSize : 0U;
        }
    }
    else
    {
        /* The DMA is at its end, and its interrupt still waits. */
    }
}

/* A byte without a DMA. */
static void byte_interrupt(void)
{
    if (rx_overrun)
    {
        /* The HAL ends the reception, and tells only its error callback. */
        uart.RxState = HAL_UART_STATE_READY;
    }
    else
    {
        rx_data[uart.RxXferSize - uart.RxXferCount] = rx_byte;
        uart.RxXferCount--;

        if (uart.RxXferCount == 0U)
        {
            uart.RxState = HAL_UART_STATE_READY;
            rx_event(EVENT_FULL, uart.RxXferSize);
        }
    }

    rx_ready   = false;
    rx_overrun = false;
}

/* The DMA is half way, or at the end. A new HAL looks how far it is by now. */
static void dma_interrupt(void)
{
    uint32_t done = uart.RxXferSize - dma_rx.Counter;

    if (rx_half)
    {
        rx_half = false;
#ifdef OLD_HAL
        done = uart.RxXferSize / 2U;
#endif
        rx_event(EVENT_HALF, done);
    }

    if (rx_full)
    {
        rx_full = false;
        done    = uart.RxXferSize - dma_rx.Counter;

        if (!goes_round())
        {
            uart.RxState = HAL_UART_STATE_READY;
        }

#ifdef OLD_HAL
        done = 0U;
#endif
        rx_event(EVENT_FULL, (done > 0U) ? done : uart.RxXferSize);
    }
}

/* The line is quiet. */
static void idle_interrupt(void)
{
    uint32_t left = by_interrupt() ? uart.RxXferCount : dma_rx.Counter;

    rx_idle = false;

    if (uart.RxState != HAL_UART_STATE_BUSY_RX)
    {
        /* The HAL has it off. */
    }
    else if ((left > 0U) && (left < uart.RxXferSize))
    {
        if (!goes_round())
        {
            /* The abort takes what waits of the DMA with it. */
            uart.RxState = HAL_UART_STATE_READY;
            rx_half      = false;
        }

        rx_event(EVENT_IDLE, uart.RxXferSize - left);
    }
#ifndef OLD_HAL
    else if ((left == uart.RxXferSize) && goes_round())
    {
        /* Right at the end of the memory. Told a second time, or before the DMA tells it. */
        rx_event(EVENT_IDLE, uart.RxXferSize);
    }
#endif
    else
    {
        /* Nothing has come. */
    }
}

/* What has happened by now, and the interrupts, when they are let. */
static void deliver(void)
{
    while ((coming_out < coming_in) && (coming_at[coming_out] <= now))
    {
        coming_out++;
        rx_quiet_at = coming_at[coming_out - 1U] + CHAR_US;
        receive(coming[coming_out - 1U], coming_noisy[coming_out - 1U]);
    }

    if (rx_quiet_at <= now)
    {
        rx_quiet_at = UINT64_MAX;
        rx_idle     = true;
    }

    while ((tx_data != NULL) && !tx_stuck && (tx_done < tx_size) &&
           ((tx_start + ((tx_done + 1ULL) * CHAR_US)) <= now))
    {
        tx_done++;
        hear(tx_data[tx_done - 1U]);
    }

    if ((primask == 0U) && !in_isr)
    {
        in_isr = true;

        if ((tx_data != NULL) && (tx_done == tx_size))
        {
            tx_data     = NULL;
            uart.gState = HAL_UART_STATE_READY;
        }

        if (rx_ready)
        {
            byte_interrupt();
        }

        if (dma_first)
        {
            dma_interrupt();
        }

        if (rx_idle)
        {
            idle_interrupt();
        }

        dma_interrupt();
        in_isr = false;
    }
}

static HAL_StatusTypeDef transmit(UART_HandleTypeDef *huart, const uint8_t *data, uint16_t size)
{
    HAL_StatusTypeDef status = HAL_OK;

    TEST_ASSERT_EQUAL_PTR(&uart, huart);
    TEST_ASSERT_EQUAL_HEX32(HAL_UART_STATE_READY, uart.gState);
    TEST_ASSERT_FALSE(in_isr);
    TEST_ASSERT_TRUE(size > 0U);

    /* It takes a moment, and the handle is locked for that. */
    locked = true;
    spend(2U);
    locked = false;

    if (tx_refused == 1U)
    {
        status = HAL_ERROR;
    }
    else
    {
        uart.gState = HAL_UART_STATE_BUSY_TX;
        tx_data     = data;
        tx_size     = size;
        tx_done     = 0U;
        tx_start    = now;
    }

    tx_refused -= (tx_refused > 0U) ? 1U : 0U;

    return status;
}

HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *huart, const uint8_t *pData, uint16_t Size)
{
    TEST_ASSERT_NULL(uart.hdmatx);

    return transmit(huart, pData, Size);
}

HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *huart, const uint8_t *pData,
                                        uint16_t Size)
{
    TEST_ASSERT_NOT_NULL(uart.hdmatx);

    return transmit(huart, pData, Size);
}

static HAL_StatusTypeDef start_receive(UART_HandleTypeDef *huart, uint8_t *data, uint16_t size)
{
    HAL_StatusTypeDef status = HAL_ERROR;

    TEST_ASSERT_EQUAL_PTR(&uart, huart);
    TEST_ASSERT_EQUAL_HEX32(HAL_UART_STATE_READY, uart.RxState);
    TEST_ASSERT_TRUE((size > 0U) && (size <= (MEMORY / 2U)));

    if (!rx_refused && !locked)
    {
        status           = HAL_OK;
        uart.RxState     = HAL_UART_STATE_BUSY_RX;
        uart.RxXferSize  = size;
        uart.RxXferCount = size;
        rx_data          = data;
        rx_half          = false;
        rx_full          = false;
        rx_idle          = false;
        rx_ready         = false;
        rx_overrun       = false;
        parity_it        = true;
        error_it         = true;
    }

    return status;
}

HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *huart, uint8_t *pData,
                                               uint16_t Size)
{
    TEST_ASSERT_FALSE(by_interrupt());
    dma_rx.Counter = Size;

    return start_receive(huart, pData, Size);
}

HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_IT(UART_HandleTypeDef *huart, uint8_t *pData,
                                              uint16_t Size)
{
    TEST_ASSERT_TRUE(by_interrupt());

    return start_receive(huart, pData, Size);
}

HAL_StatusTypeDef HAL_UART_AbortTransmit(UART_HandleTypeDef *huart)
{
    TEST_ASSERT_EQUAL_PTR(&uart, huart);
    tx_aborts++;
    tx_data     = NULL;
    uart.gState = HAL_UART_STATE_READY;

    return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Abort(UART_HandleTypeDef *huart)
{
    (void)HAL_UART_AbortTransmit(huart);
    aborts++;
    uart.RxState = HAL_UART_STATE_READY;
    rx_half      = false;
    rx_full      = false;

    return HAL_OK;
}

void uart_disable_it(UART_HandleTypeDef *huart, uint32_t it)
{
    TEST_ASSERT_EQUAL_PTR(&uart, huart);

    /* The interrupt that sends writes to the same registers. */
    TEST_ASSERT_TRUE(primask != 0U);

    if (it == UART_IT_PE)
    {
        parity_it = false;
    }
    else
    {
        TEST_ASSERT_EQUAL_HEX32(UART_IT_ERR, it);
        error_it = false;
    }
}

uint32_t dma_counter(const DMA_HandleTypeDef *hdma)
{
    TEST_ASSERT_EQUAL_PTR(&dma_rx, hdma);
    spend(1U);

    return hdma->Counter;
}

/*
 * ****************************************************************************************************
 * The application
 * ****************************************************************************************************
*/

void atc_trace_cb(atc_t *handle, bool out, const uint8_t *data, uint16_t len)
{
    TEST_ASSERT_EQUAL_PTR(&modem, handle);
    TEST_ASSERT_TRUE(len > 0U);

    if (out)
    {
        memcpy(&traced_out[traced_out_len], data, len);
        traced_out_len += len;
    }
    else
    {
        memcpy(&traced_in[traced_in_len], data, len);
        traced_in_len += len;
    }
}

static void note(const char *text, size_t len)
{
    memcpy(&events[events_len], text, len);
    events_len += (uint32_t)len;
    events[events_len] = '\0';
}

/* Writes down what it is given: "line;" or "line<bytes>;" in as many calls as it takes. */
static void on_any(atc_t *handle, const atc_message_t *message)
{
    static uint32_t expected;

    TEST_ASSERT_EQUAL_PTR(&modem, handle);
    TEST_ASSERT_FALSE(in_isr);
    TEST_ASSERT_EQUAL_UINT32(0U, primask);

    if (message->data == NULL)
    {
        TEST_ASSERT_EQUAL_UINT16(0U, message->len);
        TEST_ASSERT_EQUAL_UINT32(0U, message->offset);
        TEST_ASSERT_EQUAL_UINT32(0U, message->left);
        note(message->line, strlen(message->line));
        note(";", 1U);
    }
    else
    {
        if (message->offset == 0U)
        {
            note(message->line, strlen(message->line));
            note("<", 1U);
            expected = 0U;
        }

        TEST_ASSERT_EQUAL_UINT32(expected, message->offset);
        expected += message->len;
        note((const char *)message->data, message->len);

        if (message->left == 0U)
        {
            note(">;", 2U);
        }
    }

    spend(handler_us);

    if (in_handler != NULL)
    {
        in_handler();
    }
}

/* All of it, as atc_raw() hands it on. */
static void on_raw(atc_t *handle, const atc_message_t *message)
{
    TEST_ASSERT_EQUAL_PTR(&modem, handle);
    TEST_ASSERT_FALSE(in_isr);
    TEST_ASSERT_EQUAL_STRING("", message->line);
    TEST_ASSERT_TRUE(message->len > 0U);
    TEST_ASSERT_EQUAL_UINT32(raw_len, message->offset);
    TEST_ASSERT_EQUAL_HEX32(UINT32_MAX, message->left);
    memcpy(&raw[raw_len], message->data, message->len);
    raw_len += message->len;
    raw[raw_len] = '\0';
    spend(handler_us);
}

/* For a table with two rows that fit one line. */
static void on_other(atc_t *handle, const atc_message_t *message)
{
    (void)handle;
    note("other:", 6U);
    note(message->line, strlen(message->line));
    note(";", 1U);
}

/* Before the next part of a test. */
static void forget(void)
{
    events_len = 0U;
    events[0]  = '\0';
    raw_len    = 0U;
    raw[0]     = '\0';
}

/* A main loop with other work in it, for a while. */
static void loop(uint32_t total_us, uint32_t turn_us)
{
    uint64_t until = now + total_us;

    while (now < until)
    {
        (void)atc_process(&modem);
        spend(turn_us);
    }

    (void)atc_process(&modem);
}

/* A job to its end, in a loop with other work in it. */
static atc_err_t finish(uint32_t turn_us)
{
    atc_err_t err = atc_process(&modem);

    while (err == ATC_ERR_BUSY)
    {
        spend(turn_us);
        err = atc_process(&modem);
    }

    return err;
}

static void play(const exchange_t *exchanges, size_t count)
{
    script       = exchanges;
    script_count = count;
}

static atc_err_t command(const char *text, const char *expect)
{
    return atc_command(&modem, text, expect, answer, sizeof(answer), SOON);
}

static void init(void)
{
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_init(&modem, &uart, memory, sizeof(memory)));
}

static uint32_t random_below(uint32_t limit)
{
    seed = (seed * 1103515245U) + 12345U;

    return (seed >> 16U) % limit;
}

void setUp(void)
{
    memset(&modem, 1, sizeof(modem));
    memset(memory, 0xA5, sizeof(memory));
    memset(&uart, 0, sizeof(uart));

    uart.Init.BaudRate = 115200U;
    uart.gState        = HAL_UART_STATE_READY;
    uart.RxState       = HAL_UART_STATE_READY;
    uart.hdmarx        = (config < 4U) ? &dma_rx : NULL;
    uart.hdmatx        = ((config & 1U) != 0U) ? &dma_tx : NULL;
    dma_tx.Init.Mode   = DMA_NORMAL;
    dma_rx.Init.Mode   = (config < 2U) ? DMA_CIRCULAR : DMA_NORMAL;
    has_rtos           = (config == 1U) || (config == 2U) || (config == 5U);

    now             = 500U;
    tick_base       = 0U;
    primask         = 0U;
    in_isr          = false;
    tx_data         = NULL;
    tx_stuck        = false;
    tx_refused      = 0U;
    tx_aborts       = 0U;
    rx_half         = false;
    rx_full         = false;
    rx_idle         = false;
    rx_ready        = false;
    rx_overrun      = false;
    rx_quiet_at     = UINT64_MAX;
    rx_refused      = false;
    rx_irq          = true;
    dma_first       = true;
    woken           = 0U;
    locked          = false;
    aborts          = 0U;
    coming_in       = 0U;
    coming_out      = 0U;
    script          = NULL;
    script_count    = 0U;
    latency         = 2000U;
    echo            = false;
    heard_len       = 0U;
    wanted          = 0U;
    sent_len        = 0U;
    handler_us      = 0U;
    in_handler      = NULL;
    pauses          = 0U;
    other_thread    = NULL;
    on_lock         = NULL;
    write_begins    = false;
    mutex_made      = false;
    mutex_held      = false;
    create_answer   = OSAL_ERR_NONE;
    lock_answer     = OSAL_ERR_NONE;
    traced_out_len  = 0U;
    traced_in_len   = 0U;
    answer[0]       = 'x';
    answer[1]       = '\0';
    assert_expected = false;
    seed            = 1U;
    forget();
}

void tearDown(void)
{
    TEST_ASSERT_FALSE(mutex_held);
    TEST_ASSERT_EQUAL_UINT32(0U, primask);
}

/*
 * ****************************************************************************************************
 * Tests: init
 * ****************************************************************************************************
*/

#define ASSERTS(call)                                                                                  \
    do                                                                                                 \
    {                                                                                                  \
        assert_expected = true;                                                                        \
        if (setjmp(assert_jump) == 0)                                                                  \
        {                                                                                              \
            (void)(call);                                                                              \
            TEST_FAIL_MESSAGE("no assert_param in " #call);                                            \
        }                                                                                              \
        assert_expected = false;                                                                       \
    }                                                                                                  \
    while (false)

static void test_null_pointers(void)
{
    static const atc_event_t nobody[] = { { "RING", NULL }, { NULL, NULL } };

    ASSERTS(atc_init(NULL, &uart, memory, sizeof(memory)));
    ASSERTS(atc_init(&modem, NULL, memory, sizeof(memory)));
    ASSERTS(atc_init(&modem, &uart, NULL, sizeof(memory)));
    init();
    ASSERTS(atc_stop(NULL));
    ASSERTS(atc_start(NULL));
    ASSERTS((atc_set_events(NULL, NULL), 0));
    ASSERTS((atc_set_events(&modem, nobody), 0));
    ASSERTS((atc_irq(NULL, 1U), 0));
    ASSERTS(atc_process(NULL));
    ASSERTS(atc_write(NULL, "AT"));
    ASSERTS(atc_write(&modem, NULL));
    ASSERTS(atc_write_data(NULL, "x", 1U));
    ASSERTS(atc_write_data(&modem, NULL, 1U));
    ASSERTS(atc_raw(NULL, NULL));
    ASSERTS(atc_command(NULL, "AT", "OK", NULL, 0U, 1U));
    ASSERTS(atc_command(&modem, "AT", NULL, NULL, 0U, 1U));
    ASSERTS(atc_command_nb(NULL, "AT", "OK", NULL, 0U, 1U));
    ASSERTS(atc_command_nb(&modem, "AT", NULL, NULL, 0U, 1U));
    ASSERTS(atc_command_data(NULL, "AT", "x", 1U, "OK", NULL, 0U, 1U));
    ASSERTS(atc_command_data(&modem, NULL, "x", 1U, "OK", NULL, 0U, 1U));
    ASSERTS(atc_command_data(&modem, "AT", NULL, 1U, "OK", NULL, 0U, 1U));
    ASSERTS(atc_command_data(&modem, "AT", "x", 1U, NULL, NULL, 0U, 1U));
    ASSERTS(atc_command_data_nb(NULL, "AT", "x", 1U, "OK", NULL, 0U, 1U));
    ASSERTS(atc_command_data_nb(&modem, NULL, "x", 1U, "OK", NULL, 0U, 1U));
    ASSERTS(atc_command_data_nb(&modem, "AT", NULL, 1U, "OK", NULL, 0U, 1U));
    ASSERTS(atc_command_data_nb(&modem, "AT", "x", 1U, NULL, NULL, 0U, 1U));
}

/* Every call refuses a handle that is not set up. */
static void refused(void)
{
    const uint32_t before = aborts;

    TEST_ASSERT_EQUAL(ATC_ERR_INVALID, command("AT", "OK"));
    TEST_ASSERT_EQUAL(ATC_ERR_INVALID, atc_command_nb(&modem, "AT", "OK", NULL, 0U, SOON));
    TEST_ASSERT_EQUAL(ATC_ERR_INVALID, atc_command_data(&modem, "AT", "x", 1U, "OK", NULL, 0U, SOON));
    TEST_ASSERT_EQUAL(ATC_ERR_INVALID,
                      atc_command_data_nb(&modem, "AT", "x", 1U, "OK", NULL, 0U, SOON));
    TEST_ASSERT_EQUAL(ATC_ERR_INVALID, atc_process(&modem));
    TEST_ASSERT_EQUAL(ATC_ERR_INVALID, atc_write(&modem, "AT"));
    TEST_ASSERT_EQUAL(ATC_ERR_INVALID, atc_write_data(&modem, "AT", 2U));
    TEST_ASSERT_EQUAL(ATC_ERR_INVALID, atc_raw(&modem, NULL));
    TEST_ASSERT_EQUAL(ATC_ERR_INVALID, atc_stop(&modem));
    atc_irq(&modem, 1U);
    TEST_ASSERT_EQUAL_UINT32(before, aborts);
    TEST_ASSERT_EQUAL_HEX32(HAL_UART_STATE_READY, uart.RxState);
    TEST_ASSERT_EQUAL_UINT32(0U, sent_len);
}

static void test_init_looks_at_what_it_is_given(void)
{
    TEST_ASSERT_EQUAL(ATC_ERR_INVALID, atc_init(&modem, &uart, memory, ATC_SIZE_MIN - 1U));
    refused();
    TEST_ASSERT_EQUAL(ATC_ERR_INVALID, atc_start(&modem));

    uart.Init.BaudRate = 0U;
    TEST_ASSERT_EQUAL(ATC_ERR_INVALID, atc_init(&modem, &uart, memory, sizeof(memory)));
    refused();
    uart.Init.BaudRate = 115200U;

    uart.hdmatx      = &dma_tx;
    dma_tx.Init.Mode = DMA_CIRCULAR;
    TEST_ASSERT_EQUAL(ATC_ERR_INVALID, atc_init(&modem, &uart, memory, sizeof(memory)));
    refused();
    dma_tx.Init.Mode = DMA_NORMAL;

    create_answer = OSAL_ERR_MUTEX;
    TEST_ASSERT_EQUAL(ATC_ERR_MUTEX, atc_init(&modem, &uart, memory, sizeof(memory)));
    refused();
    create_answer = OSAL_ERR_NONE;

    TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_init(&modem, &uart, memory, ATC_SIZE_MIN));
}

static void test_init_starts_to_receive(void)
{
    init();
    TEST_ASSERT_EQUAL_UINT32(1U, aborts);
    TEST_ASSERT_EQUAL_HEX32(HAL_UART_STATE_BUSY_RX, uart.RxState);
    TEST_ASSERT_EQUAL_PTR(memory, rx_data);
    TEST_ASSERT_EQUAL_UINT16(by_interrupt() ? (RING / 2U) : RING, uart.RxXferSize);
    TEST_ASSERT_FALSE(parity_it);
    TEST_ASSERT_FALSE(error_it);
    TEST_ASSERT_EQUAL_UINT32(0U, modem.data.lost);
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_process(&modem));
    TEST_ASSERT_EQUAL_UINT32(0U, sent_len);
}

/* An odd size gives its last byte to the line. */
static void test_the_smallest_memory(void)
{
    static const exchange_t talk[] = {
        { "AT+GMR", "\r\n+GMR: 3456789012345678901234567\r\n\r\nOK\r\n", 0U, NULL },
    };
    uint8_t tight[ATC_SIZE_MIN + 1U + 4U];

    memset(tight, 0x5A, sizeof(tight));
    play(talk, COUNT(talk));
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_init(&modem, &uart, tight, ATC_SIZE_MIN + 1U));
    TEST_ASSERT_EQUAL_UINT16(by_interrupt() ? 16U : 32U, uart.RxXferSize);
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, command("AT+GMR", "OK"));
    TEST_ASSERT_EQUAL_STRING("+GMR: 3456789012345678901234567", answer);
    TEST_ASSERT_EACH_EQUAL_HEX8(0x5A, &tight[ATC_SIZE_MIN + 1U], 4U);
}

/*
 * ****************************************************************************************************
 * Tests: commands and their answers
 * ****************************************************************************************************
*/

static void test_a_command_and_its_answer(void)
{
    static const exchange_t talk[] = {
        { "AT", "\r\nOK\r\n", 0U, NULL },
        { "AT+CSQ", "\r\n+CSQ: 27,99\r\n\r\nOK\r\n", 0U, NULL },
        { "ATI", "\r\nQuectel\r\nBG96\r\nRevision: BG96MAR02A07M1G\r\n\r\nOK\r\n", 0U, NULL },
    };

    init();
    play(talk, COUNT(talk));
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, command("AT", "OK"));
    TEST_ASSERT_EQUAL_STRING("", answer);
    TEST_ASSERT_EQUAL_UINT32(4U, sent_len);
    TEST_ASSERT_EQUAL_MEMORY("AT\r\n", sent, 4U);
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, command("AT+CSQ", "OK"));
    TEST_ASSERT_EQUAL_STRING("+CSQ: 27,99", answer);
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, command("ATI", "OK"));
    TEST_ASSERT_EQUAL_STRING("Quectel\nBG96\nRevision: BG96MAR02A07M1G", answer);
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_command(&modem, "ATI", "OK", NULL, 0U, SOON));
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_command(&modem, "ATI", "OK", NULL, 100U, SOON));

    /* An answer is given at once, not at the end of its time. */
    TEST_ASSERT_TRUE(now < 60000U);
    TEST_ASSERT_EQUAL_UINT32(1U, tx_aborts);
}

/* Some modules end a line with one character, or put more in front. */
static void test_the_ends_of_lines(void)
{
    static const exchange_t talk[] = {
        { "AT1", "+A: 1\rOK\r", 0U, NULL },
        { "AT2", "+A: 1\nOK\n", 0U, NULL },
        { "AT3", "\r\r\n  +A: 1\r\r\n\r\n\r\nOK\r\r\n", 0U, NULL },
    };

    init();
    play(talk, COUNT(talk));

    for (uint32_t i = 0U; i < COUNT(talk); i++)
    {
        TEST_ASSERT_EQUAL(ATC_ERR_NONE, command(talk[i].command, "OK"));
        TEST_ASSERT_EQUAL_STRING("+A: 1", answer);
    }

    /* A zero is noise, wherever it is. */
    latency = 0U;
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_command_nb(&modem, "ATX", "OK", answer, 100U, SOON));
    loop(5000U, 100U);
    say_bytes("\0+B\0: 2\0\r\n\0O\0K\r\n", 17U);
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, finish(100U));
    TEST_ASSERT_EQUAL_STRING("+B: 2", answer);
}

static void test_the_module_says_no(void)
{
    static const exchange_t talk[] = {
        { "AT1", "\r\nERROR\r\n", 0U, NULL },
        { "AT2", "\r\n+CME ERROR: 10\r\n", 0U, NULL },
        { "AT3", "\r\n+CMS ERROR: 305\r\n", 0U, NULL },
        { "AT4", "busy p...\r\n", 0U, NULL },
        { "AT5", "\r\n+A: 1\r\n+A: 2\r\n\r\nERROR\r\n", 0U, NULL },
        { "AT6", "\r\nERRORS: 0\r\nNO ERROR\r\nOK\r\n", 0U, NULL },
        { "AT7", "busy s...\r\n", 0U, NULL },
        { "AT8", "ERROR:(17)\r\n", 0U, NULL },
    };

    init();
    play(talk, COUNT(talk));
    TEST_ASSERT_EQUAL(ATC_ERR_ERROR, command("AT1", "OK"));
    TEST_ASSERT_EQUAL_STRING("ERROR", answer);
    TEST_ASSERT_EQUAL(ATC_ERR_ERROR, command("AT2", "+CGREG:"));
    TEST_ASSERT_EQUAL_STRING("+CME ERROR: 10", answer);
    TEST_ASSERT_EQUAL(ATC_ERR_ERROR, command("AT3", "SEND OK"));
    TEST_ASSERT_EQUAL_STRING("+CMS ERROR: 305", answer);
    TEST_ASSERT_EQUAL(ATC_ERR_ERROR, command("AT4", "OK"));
    TEST_ASSERT_EQUAL_STRING("busy p...", answer);
    TEST_ASSERT_EQUAL(ATC_ERR_ERROR, command("AT5", "OK"));
    TEST_ASSERT_EQUAL_STRING("+A: 1\n+A: 2\nERROR", answer);
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, command("AT6", "OK"));
    TEST_ASSERT_EQUAL_STRING("ERRORS: 0\nNO ERROR", answer);
    TEST_ASSERT_EQUAL(ATC_ERR_ERROR, command("AT7", "OK"));
    TEST_ASSERT_EQUAL(ATC_ERR_ERROR, command("AT8", "OK"));
    TEST_ASSERT_EQUAL_STRING("ERROR:(17)", answer);
    TEST_ASSERT_TRUE(now < 60000U);
}

/* The OK and the line that matters come in either order. */
static void test_what_is_expected(void)
{
    static const exchange_t talk[] = {
        { "AT+CIPOPEN=0", "\r\nOK\r\n\r\n+CIPOPEN: 0,0\r\n", 0U, NULL },
        { "AT+CIPOPEN=1", "\r\n+CIPOPEN: 1,0\r\n\r\nOK\r\n", 0U, NULL },
        { "AT+CIPSTART", "\r\nOK\r\n\r\nCONNECT OK\r\n", 0U, NULL },
        { "AT+CIPSTART=1", "\r\nOK\r\n\r\nSTATE: IP INITIAL\r\n\r\nCONNECT FAIL\r\n", 0U, NULL },
        { "AT+CIPSHUT", "\r\nSHUT OK\r\n", 0U, NULL },
        { "AT+CIFSR", "\r\n10.78.245.128\r\n", 0U, NULL },
        { "AT+CIPSTART=0", "\r\nOK\r\n\r\n0, CONNECT OK\r\n", 0U, NULL },
        { "AT+QIOPEN", "\r\nOK\r\n\r\n+QIURC: 1\r\n+QIOPEN: 0,0\r\n", 0U, NULL },
    };

    init();
    play(talk, COUNT(talk));
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, command("AT+CIPOPEN=0", "+CIPOPEN:"));
    TEST_ASSERT_EQUAL_STRING("+CIPOPEN: 0,0", answer);
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, command("AT+CIPOPEN=1", "+CIPOPEN:"));
    TEST_ASSERT_EQUAL_STRING("+CIPOPEN: 1,0", answer);
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, command("AT+CIPOPEN=0", "+CIPOPEN: <id>,0|+CIPOPEN:"));
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, command("AT+CIPOPEN=1", "+CIPOPEN: <id>,0|+CIPOPEN:"));
    TEST_ASSERT_EQUAL(ATC_ERR_ERROR, command("AT+CIPOPEN=0", "+CIPOPEN: <id>,1|+CIPOPEN:"));
    TEST_ASSERT_EQUAL(ATC_ERR_ERROR, command("AT+CIPOPEN=1", "+CIPOPEN: <id>,1|+CIPOPEN:"));
    TEST_ASSERT_EQUAL_STRING("+CIPOPEN: 1,0", answer);

    /* The OK of the second one was waited for, so it is not the answer to the next. */
    TEST_ASSERT_EQUAL(ATC_ERR_TIMEOUT, command("AT+NOTHING", "OK"));

    TEST_ASSERT_EQUAL(ATC_ERR_NONE, command("AT+CIPSTART", "CONNECT OK|CONNECT FAIL"));
    TEST_ASSERT_EQUAL_STRING("CONNECT OK", answer);
    TEST_ASSERT_EQUAL(ATC_ERR_ERROR, command("AT+CIPSTART=1", "CONNECT OK|CONNECT FAIL"));
    TEST_ASSERT_EQUAL_STRING("STATE: IP INITIAL\nCONNECT FAIL", answer);
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, command("AT+CIPSHUT", "SHUT OK"));
    TEST_ASSERT_EQUAL_STRING("SHUT OK", answer);
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, command("AT+CIFSR", "<a>.<b>.<c>.<d>"));
    TEST_ASSERT_EQUAL_STRING("10.78.245.128", answer);
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, command("AT+CIPSTART=0", "0, CONNECT OK|0, CONNECT FAIL"));
    TEST_ASSERT_EQUAL_STRING("0, CONNECT OK", answer);
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, command("AT+QIOPEN", "+QIOPEN: 0,0|+QIOPEN:"));
    TEST_ASSERT_EQUAL_STRING("+QIURC: 1\n+QIOPEN: 0,0", answer);
    TEST_ASSERT_EQUAL(ATC_ERR_TIMEOUT, command("AT+QIOPEN", "CONNECT"));
}

/* The first line that fits decides, however many more of them come. */
static void test_the_first_line_counts(void)
{
    static const exchange_t talk[] = {
        { "AT+A", "+A: 1\r\n+A: 0\r\nOK\r\n", 0U, NULL },
        { "AT+B", "+A: 0\r\n+A: 1\r\nOK\r\n", 0U, NULL },
    };

    init();
    play(talk, COUNT(talk));
    TEST_ASSERT_EQUAL(ATC_ERR_ERROR, command("AT+A", "+A: 0|+A: 1"));
    TEST_ASSERT_EQUAL_STRING("+A: 1\n+A: 0", answer);
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, command("AT+B", "+A: 0|+A: 1"));
    TEST_ASSERT_EQUAL_STRING("+A: 0\n+A: 1", answer);
}

static void test_the_echo(void)
{
    static const char       longer[] = "AT+HTTPPARA=\"URL\",\"http://nimaltd.com/0123456789/"
                                       "0123456789/0123456789/0123456789/0123456789/0123456789/"
                                       "0123456789/0123456789/0123456789/0123456789/0123456789/\"";
    static const exchange_t talk[]   = {
        { "AT", "\r\nOK\r\n", 0U, NULL },
        { "AT+CSQ", "\r\n+CSQ: 27,99\r\n\r\nOK\r\n", 0U, NULL },
        { "AT+A", "\r\nAT\r\nAT+AB\r\nOK\r\n", 0U, NULL },
        { longer, "\r\nOK\r\n", 0U, NULL },
        { "AT+CMGS=1", "> ", 3U, "\r\n+CMGS: 5\r\n\r\nOK\r\n" },
    };

    TEST_ASSERT_TRUE(strlen(longer) >= RING);
    init();
    echo = true;
    play(talk, COUNT(talk));
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, command("AT", "OK"));
    TEST_ASSERT_EQUAL_STRING("", answer);
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, command("AT+CSQ", "OK"));
    TEST_ASSERT_EQUAL_STRING("+CSQ: 27,99", answer);
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, command("AT+A", "OK"));
    TEST_ASSERT_EQUAL_STRING("AT\nAT+AB", answer);
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, command(longer, "OK"));
    TEST_ASSERT_EQUAL_STRING("", answer);
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_command_data(&modem, "AT+CMGS=1", "Hi\x1A", 3U, "+CMGS:",
                                                     answer, sizeof(answer), SOON));
    TEST_ASSERT_EQUAL_STRING("+CMGS: 5", answer);
}

/* Without the room for an answer it is cut, and says so. */
static void test_the_room_for_an_answer(void)
{
    static const exchange_t talk[] = {
        { "AT+A", "+A: 1\r\n+A: 2\r\nOK\r\n", 0U, NULL },
        { "AT+B", "+A: 1\r\nERROR\r\n", 0U, NULL },
    };
    static const char       whole[] = "+A: 1\n+A: 2";

    init();
    play(talk, COUNT(talk));

    for (size_t size = 1U; size <= (sizeof(whole) + 1U); size++)
    {
        atc_err_t err;

        memset(answer, 'z', sizeof(answer));
        err = atc_command(&modem, "AT+A", "OK", answer, size, SOON);
        TEST_ASSERT_EQUAL((size < sizeof(whole)) ? ATC_ERR_SIZE : ATC_ERR_NONE, err);
        TEST_ASSERT_EQUAL_size_t((size < sizeof(whole)) ? (size - 1U) : strlen(whole), strlen(answer));
        TEST_ASSERT_EQUAL_INT(0, strncmp(whole, answer, strlen(answer)));
        TEST_ASSERT_EQUAL('z', answer[size]);
    }

    /* None at all is no fault, and a command that failed has failed. */
    answer[0] = 'z';
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_command(&modem, "AT+A", "OK", answer, 0U, SOON));
    TEST_ASSERT_EQUAL('z', answer[0]);
    TEST_ASSERT_EQUAL(ATC_ERR_ERROR, atc_command(&modem, "AT+B", "OK", answer, 4U, SOON));
    TEST_ASSERT_EQUAL_STRING("+A:", answer);
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, command("AT+A", "OK"));
}

/* A line longer than its half of the memory. */
static void test_a_line_that_is_too_long(void)
{
    static char       reply[RING + 40U];
    static exchange_t talk[] = {
        { "AT+A", reply, 0U, NULL },
    };

    init();
    play(talk, COUNT(talk));

    for (uint32_t len = RING - 3U; len < (RING + 3U); len++)
    {
        memset(reply, 'a', len);
        strcpy(&reply[len], "\r\nb\r\nOK\r\n");
        TEST_ASSERT_EQUAL((len < RING) ? ATC_ERR_NONE : ATC_ERR_SIZE, command("AT+A", "OK"));
        reply[(len < RING) ? len : (RING - 1U)] = '\0';
        TEST_ASSERT_EQUAL_size_t(strlen(reply) + 2U, strlen(answer));
        TEST_ASSERT_EQUAL_STRING("\nb", &answer[strlen(reply)]);
        TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_command_nb(&modem, "AT+B", "OK", NULL, 0U, 1U));
        TEST_ASSERT_EQUAL(ATC_ERR_TIMEOUT, finish(100U));
    }
}

/* Only to wait, for a module that starts up. */
static void test_a_wait_without_a_command(void)
{
    init();
    say_later(150000U, "\xFF\r\nRDY\r\n\r\n+CPIN: READY\r\n");
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_command(&modem, NULL, "+CPIN:", answer, sizeof(answer), 5000U));
    TEST_ASSERT_EQUAL_STRING("\xFF\nRDY\n+CPIN: READY", answer);
    TEST_ASSERT_EQUAL_UINT32(0U, sent_len);

    /* What is there already counts. */
    say("OK\r\n");
    spend(1000U);
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_command(&modem, NULL, "OK", answer, sizeof(answer), 0U));
    TEST_ASSERT_EQUAL(ATC_ERR_TIMEOUT, atc_command(&modem, NULL, "OK", answer, sizeof(answer), 10U));
}

/*
 * ****************************************************************************************************
 * Tests: data after a prompt
 * ****************************************************************************************************
*/

static void test_data_after_every_prompt(void)
{
    static const exchange_t talk[] = {
        { "AT+CIPSEND=5", "\r\nOK\r\n> ", 5U, "\r\nRecv 5 bytes\r\n\r\nSEND OK\r\n" },
        { "AT+CIPSEND=0,5", "\r\n>", 5U, "\r\nOK\r\n\r\n+CIPSEND: 0,5,5\r\n" },
        { "AT+USOWR=0,5", "\r\n@", 5U, "\r\n+USOWR: 0,5\r\n\r\nOK\r\n" },
        { "AT+QHTTPURL=5", "\r\nCONNECT\r\n", 5U, "\r\nOK\r\n" },
        { "AT+HTTPDATA=5", "\r\nDOWNLOAD\r\n", 5U, "\r\nOK\r\n" },
    };
    static const char       *expect[] = { "SEND OK|SEND FAIL", "+CIPSEND:", "+USOWR:", "OK", "OK" };
    static const char       *full[]   = { "Recv 5 bytes\nSEND OK", "+CIPSEND: 0,5,5", "+USOWR: 0,5", "",
                                          "" };
    static const uint8_t    data[]    = { 0x00U, 0x0DU, 0x0AU, 0xFFU, '>' };

    init();
    play(talk, COUNT(talk));

    for (uint32_t i = 0U; i < COUNT(talk); i++)
    {
        const uint32_t before = sent_len;
        const size_t   len    = strlen(talk[i].command) + 2U;

        TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_command_data(&modem, talk[i].command, data, sizeof(data),
                                                         expect[i], answer, sizeof(answer), SOON));
        TEST_ASSERT_EQUAL_STRING(full[i], answer);
        TEST_ASSERT_EQUAL_UINT32(before + len + sizeof(data), sent_len);
        TEST_ASSERT_EQUAL_MEMORY(talk[i].command, &sent[before], len - 2U);
        TEST_ASSERT_EQUAL_MEMORY(data, &sent[before + len], sizeof(data));
    }

    TEST_ASSERT_TRUE(now < 100000U);
}

static void test_data_that_is_not_taken(void)
{
    static const exchange_t talk[] = {
        { "AT1", "\r\nlink is not valid\r\n\r\nERROR\r\n", 0U, NULL },
        { "AT2", "\r\nOK\r\n>", 5U, "\r\nSEND FAIL\r\n" },
        { "AT3", "\r\nOK\r\nSEND OK\r\n+A>: 1\r\n", 0U, NULL },
        { "AT4", "\r\n>", 5U, "\r\n+CME ERROR: 3\r\n" },
        { "AT5", "\r\n+A: 1\r\nCONNECT FAIL\r\n>", 5U, "\r\n>\r\n+A: 2\r\nOK\r\n" },
        { "AT6", "\r\n> \r\nOK\r\n", 0U, NULL },
    };

    init();
    play(talk, COUNT(talk));
    TEST_ASSERT_EQUAL(ATC_ERR_ERROR, atc_command_data(&modem, "AT1", "abcde", 5U, "SEND OK", answer,
                                                      sizeof(answer), SOON));
    TEST_ASSERT_EQUAL_STRING("link is not valid\nERROR", answer);
    TEST_ASSERT_EQUAL_UINT32(5U, sent_len);

    TEST_ASSERT_EQUAL(ATC_ERR_ERROR, atc_command_data(&modem, "AT2", "abcde", 5U, "SEND OK|SEND FAIL",
                                                      answer, sizeof(answer), SOON));
    TEST_ASSERT_EQUAL_STRING("SEND FAIL", answer);
    TEST_ASSERT_EQUAL_UINT32(15U, sent_len);

    /* No prompt, so nothing is sent, and what looks like the end is not. */
    TEST_ASSERT_EQUAL(ATC_ERR_TIMEOUT, atc_command_data(&modem, "AT3", "abcde", 5U, "SEND OK", answer,
                                                        sizeof(answer), SOON));
    TEST_ASSERT_EQUAL_UINT32(20U, sent_len);
    TEST_ASSERT_EQUAL_STRING("SEND OK\n+A>: 1", answer);

    TEST_ASSERT_EQUAL(ATC_ERR_ERROR, atc_command_data(&modem, "AT4", "abcde", 5U, "OK", answer,
                                                      sizeof(answer), SOON));
    TEST_ASSERT_EQUAL_STRING("+CME ERROR: 3", answer);

    /* The second prompt asks for nothing. An expected line in front of the data is not counted. */
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_command_data(&modem, "AT5", "abcde", 5U, "+A: 2|+A:", answer,
                                                     sizeof(answer), SOON));
    TEST_ASSERT_EQUAL_STRING("+A: 1\nCONNECT FAIL\n>\n+A: 2", answer);
    TEST_ASSERT_EQUAL_UINT32(40U, sent_len);

    /* Without data a prompt is a line. */
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, command("AT6", "OK"));
    TEST_ASSERT_EQUAL_STRING("> ", answer);
}

static void test_arguments_that_do_not_fit(void)
{
    static char huge[70000];

    init();
    memset(huge, 'A', sizeof(huge) - 1U);
    TEST_ASSERT_EQUAL(ATC_ERR_INVALID, command("", "OK"));
    TEST_ASSERT_EQUAL_STRING("", answer);
    TEST_ASSERT_EQUAL(ATC_ERR_INVALID, atc_process(&modem));
    TEST_ASSERT_EQUAL(ATC_ERR_INVALID, command(huge, "OK"));
    TEST_ASSERT_EQUAL(ATC_ERR_INVALID,
                      atc_command_data(&modem, "AT", "x", 0U, "OK", answer, sizeof(answer), SOON));
    TEST_ASSERT_EQUAL(ATC_ERR_INVALID, atc_write(&modem, ""));
    TEST_ASSERT_EQUAL(ATC_ERR_INVALID, atc_write(&modem, huge));
    TEST_ASSERT_EQUAL_UINT32(0U, sent_len + traced_out_len);
    huge[65535] = '\0';
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_write(&modem, huge));
    TEST_ASSERT_EQUAL_UINT32(65535U, sent_len);
    sent_len       = 0U;
    traced_out_len = 0U;
    TEST_ASSERT_EQUAL(ATC_ERR_TIMEOUT, command(huge, "OK"));
    TEST_ASSERT_EQUAL_UINT32(65537U, sent_len);
}

/*
 * ****************************************************************************************************
 * Tests: time
 * ****************************************************************************************************
*/

/* Milliseconds a command took that gets no answer. */
static uint32_t silence(uint32_t timeout_ms)
{
    uint64_t start = now;

    TEST_ASSERT_EQUAL(ATC_ERR_TIMEOUT,
                      atc_command(&modem, "AT", "OK", answer, sizeof(answer), timeout_ms));

    return (uint32_t)((now - start) / 1000U);
}

static void test_a_module_that_does_not_answer(void)
{
    static const uint32_t ticks[] = { 0U, 0xFFFFFFF0U, 0xFFFFFFFFU, 0x7FFFFFF0U };

    for (uint32_t i = 0U; i < COUNT(ticks); i++)
    {
        setUp();
        tick_base = ticks[i];
        init();
        TEST_ASSERT_UINT32_WITHIN(4U, 4U, silence(0U));
        TEST_ASSERT_UINT32_WITHIN(4U, 304U, silence(300U));
        TEST_ASSERT_UINT32_WITHIN(4U, 2004U, silence(2000U));
        TEST_ASSERT_EQUAL_UINT32(1U, tx_aborts);
        TEST_ASSERT_EQUAL(ATC_ERR_TIMEOUT, atc_process(&modem));
    }
}

static void test_an_answer_at_the_last_moment(void)
{
    static const exchange_t talk[] = {
        { "AT", "\r\nOK\r\n", 0U, NULL },
    };

    init();
    play(talk, COUNT(talk));
    latency = 295000U;
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, command("AT", "OK"));
    latency = 310000U;
    TEST_ASSERT_EQUAL(ATC_ERR_TIMEOUT, command("AT", "OK"));

    /* The late one is nobody's. */
    loop(20000U, 100U);
    TEST_ASSERT_EQUAL(ATC_ERR_TIMEOUT, atc_command(&modem, "ATX", "OK", answer, 10U, 20U));

    /* An hour, and then some. */
    latency = 3600000000U;
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_command_nb(&modem, "AT", "OK", answer, 10U, HAL_MAX_DELAY));
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, finish(1000000U));
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_command_nb(&modem, "ATX", "OK", answer, 10U, 0xFFFFFFFEU));
    spend(4294967290000ULL);
    TEST_ASSERT_EQUAL(ATC_ERR_BUSY, atc_process(&modem));
}

/* The loop comes by less often than the module is given, and nothing is lost by that. */
static void test_a_loop_that_is_slow(void)
{
    static const exchange_t talk[] = {
        { "AT", "\r\nOK\r\n", 0U, NULL },
        { "AT+CIPSEND=3", "\r\nOK\r\n>", 3U, "\r\nSEND OK\r\n" },
    };

    init();
    play(talk, COUNT(talk));
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_command_nb(&modem, "AT", "OK", answer, 10U, 5U));
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, finish(50000U));
    TEST_ASSERT_EQUAL(ATC_ERR_NONE,
                      atc_command_data_nb(&modem, "AT+CIPSEND=3", "abc", 3U, "SEND OK", answer, 10U,
                                          120U));
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, finish(50000U));
    TEST_ASSERT_EQUAL_STRING("SEND OK", answer);

    /* Its time begins when the loop has seen the command go. */
    latency = 51000U;
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_command_nb(&modem, "AT", "OK", answer, 10U, 30U));
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, finish(50000U));
    latency = 2000U;

    /* Even one that takes seconds. */
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_command_nb(&modem, "AT", "OK", answer, 10U, 5U));
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, finish(5000000U));
}

/* Data takes long on the wire, and that is not the module's time. */
static void test_the_time_of_long_data(void)
{
    static uint8_t          data[4000];
    static const exchange_t talk[] = {
        { "AT+CIPSEND=4000", ">", 4000U, "\r\nSEND OK\r\n" },
        { "AT+CIPSEND=1", ">", 4000U, "" },
    };
    uint64_t                start;

    init();
    play(talk, COUNT(talk));
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_command_data(&modem, "AT+CIPSEND=4000", data, 4000U, "SEND OK",
                                                     answer, sizeof(answer), 10U));
    TEST_ASSERT_TRUE(now > 340000U);

    /* The module's own time comes on top. */
    start = now;
    TEST_ASSERT_EQUAL(ATC_ERR_TIMEOUT, atc_command_data(&modem, "AT+CIPSEND=1", data, 4000U, "SEND OK",
                                                        answer, sizeof(answer), 500U));
    TEST_ASSERT_UINT32_WITHIN(6000U, 888000U, (uint32_t)(now - start));
}

/*
 * ****************************************************************************************************
 * Tests: a UART that does not send
 * ****************************************************************************************************
*/

static void test_a_uart_that_refuses(void)
{
    static const exchange_t talk[] = {
        { "AT", "\r\nOK\r\n", 0U, NULL },
        { "AT+D", "\r\n>", 3U, "\r\nOK\r\n" },
    };

    init();
    play(talk, COUNT(talk));

    /* The command, the end of its line, and the data. */
    for (uint32_t i = 1U; i <= 3U; i++)
    {
        tx_refused = i;
        TEST_ASSERT_EQUAL(ATC_ERR_UART,
                          atc_command_data(&modem, "AT+D", "abc", 3U, "OK", answer, 10U, SOON));
        TEST_ASSERT_EQUAL_UINT32(0U, tx_refused);
        wanted    = 0U;
        heard_len = 0U;
        TEST_ASSERT_EQUAL(ATC_ERR_NONE, command("AT", "OK"));
    }

    tx_refused = 1U;
    TEST_ASSERT_EQUAL(ATC_ERR_UART, atc_command_nb(&modem, "AT", "OK", answer, 10U, SOON));
    TEST_ASSERT_EQUAL(ATC_ERR_UART, atc_process(&modem));
    tx_refused = 1U;
    TEST_ASSERT_EQUAL(ATC_ERR_UART, atc_write(&modem, "AT"));
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, command("AT", "OK"));
}

/* A module whose flow control never lets a byte go. */
static void stick(void)
{
    if (tx_done == 1U)
    {
        tx_stuck = true;
    }
}

static void test_a_uart_that_hangs(void)
{
    static const exchange_t talk[] = {
        { "AT", "\r\nOK\r\n", 0U, NULL },
        { "AT+D", "\r\n>", 300U, "\r\nOK\r\n" },
    };
    static uint8_t data[300];
    uint64_t       start;

    init();
    play(talk, COUNT(talk));

    /* Even one that may take for ever. */
    tx_stuck = true;
    start    = now;
    TEST_ASSERT_EQUAL(ATC_ERR_UART, atc_command(&modem, "AT", "OK", answer, 10U, HAL_MAX_DELAY));
    TEST_ASSERT_UINT32_WITHIN(5000U, 1004000U, (uint32_t)(now - start));
    TEST_ASSERT_EQUAL_UINT32(2U, tx_aborts);
    TEST_ASSERT_EQUAL_HEX32(HAL_UART_STATE_READY, uart.gState);

    start = now;
    TEST_ASSERT_EQUAL(ATC_ERR_UART, atc_write(&modem, "AT\r\n"));
    TEST_ASSERT_UINT32_WITHIN(5000U, 1004000U, (uint32_t)(now - start));
    TEST_ASSERT_EQUAL_UINT32(3U, tx_aborts);
    TEST_ASSERT_EQUAL_HEX32(HAL_UART_STATE_READY, uart.gState);

    /* In the middle of the data. */
    tx_stuck     = false;
    heard_len    = 0U;
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_command_data_nb(&modem, "AT+D", data, 300U, "OK", NULL, 0U,
                                                        400U));
    while (tx_size != 300U)
    {
        TEST_ASSERT_EQUAL(ATC_ERR_BUSY, atc_process(&modem));
        spend(20U);
    }

    spend(CHAR_US * 10U);
    tx_stuck = true;
    TEST_ASSERT_EQUAL(ATC_ERR_UART, finish(20U));
    TEST_ASSERT_EQUAL_UINT32(4U, tx_aborts);
    tx_stuck  = false;
    wanted    = 0U;
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, command("AT", "OK"));

    /* In the middle of the command. */
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_command_nb(&modem, "AT", "OK", NULL, 0U, SOON));
    while (!tx_stuck)
    {
        spend(5U);
        stick();
    }

    TEST_ASSERT_EQUAL(ATC_ERR_UART, finish(20U));
    TEST_ASSERT_EQUAL_UINT32(5U, tx_aborts);
}

/*
 * ****************************************************************************************************
 * Tests: lines the module sends by itself
 * ****************************************************************************************************
*/

static const atc_event_t table[] = {
    { "+CMTI:", on_any },
    { "RING", on_any },
    { "RING", on_other },
    { "+CREG:", on_any },
    { "+CGREG: <n>", on_any },
    { "+CIPRXGET: 1,", on_any },
    { "+IPD,<len>:", on_any },
    { "+IPD,<id>,<len>:", on_any },
    { "+IPD<len>", on_any },
    { "+RECEIVE,<id>,<len>", on_any },
    { "+RECEIVE,<id>,<len>:<rest>", on_any },
    { "+CIPRXGET: 2,<id>,<len>,<rest>", on_any },
    { "+CIPRECVDATA:<len>,", on_any },
    { "<id>,CLOSED", on_any },
    { "CLOSED", on_any },
    { "+QIURC: \"recv\",<id>,<len>", on_any },
    { NULL, NULL },
};

static void init_events(void)
{
    init();
    atc_set_events(&modem, table);
}

static void test_lines_that_fit_a_pattern(void)
{
    static const struct
    {
        const char *pattern;
        const char *line;
        bool       fits;

    } pairs[] = {
        { "RING", "RING", true },
        { "RING", "RINGS", false },
        { "RING", "RIN", false },
        { "RING", "ring", false },
        { "+CMTI:", "+CMTI: \"SM\",3", true },
        { "+CMTI:", "+CMTI:", true },
        { "+CMTI:", "+CMT: 1", false },
        { "+CMTI: ", "+CMTI:", false },
        { "0,1", "0,10", false },
        { "0,1", "0,1", true },
        { "<id>, CLOSED", "3, CLOSED", true },
        { "<id>, CLOSED", "3, CLOSED OK", false },
        { "<id>, CLOSED", "CLOSED", false },
        { "<id>, CLOSED", ", CLOSED", true },
        { "+A: <a>,<b>", "+A: 1,2", true },
        { "+A: <a>,<b>", "+A: 1,", true },
        { "+A: <a>,<b>", "+A: 1", false },
        { "+A: <a>,<b>", "+A: 1,2,3", true },
        { "+A: <a>,0", "+A: 17,0", true },
        { "+A: <a>,0", "+A: 17,01", false },
        { "+A: <a>,0", "+A: 17,1", false },
        { "<any>", "anything at all", true },
        { "<any>|x", "anything at all", true },
        { "x|<any>", "anything at all", false },
        { "RING|x", "RING", true },
        { "", "anything at all", true },
        { "<", "anything at all", true },
        { "+A: <lens>", "+A: 5", true },
    };

    init();

    for (uint32_t i = 0U; i < COUNT(pairs); i++)
    {
        const atc_event_t row[] = { { pairs[i].pattern, on_any }, { NULL, NULL } };
        char              expected[40];

        snprintf(expected, sizeof(expected), "%s;", pairs[i].line);
        atc_set_events(&modem, row);
        forget();
        say(pairs[i].line);
        say("\r\n");
        loop(5000U, 50U);
        TEST_ASSERT_EQUAL_STRING_MESSAGE(pairs[i].fits ? expected : "", events, pairs[i].pattern);
    }

    atc_set_events(&modem, NULL);
    forget();
    say("RING\r\n");
    loop(5000U, 50U);
    TEST_ASSERT_EQUAL_STRING("", events);
}

static void test_events_with_and_without_a_command(void)
{
    static const atc_event_t all[] = { { "<whatever>", on_any }, { NULL, NULL } };
    static const exchange_t talk[] = {
        { "AT+CSQ", "\r\nRING\r\n\r\n+CSQ: 27,99\r\n\r\n+CMTI: \"SM\",3\r\n\r\nOK\r\n"
                    "\r\n+CREG: 1\r\n", 0U, NULL },
        { "AT+CREG?", "\r\nRING\r\n+CREG: 0,1\r\nOK\r\n", 0U, NULL },
        { "AT+CGREG?", "\r\n+CREG: 5\r\n+CGREG: 0,1\r\nOK\r\n", 0U, NULL },
        { "AT+COPS?", "\r\n+CMTI: 7\r\n+COPS: 0\r\nOK\r\n", 0U, NULL },
        { "AT+CREG=1", "\r\n+CREG: 5\r\n>", 1U, "\r\nOK\r\n" },
        { "AT+CIPRXGET=4,0", "\r\n+CIPRXGET: 1,0\r\n+CIPRXGET: 4,0,512\r\nOK\r\n", 0U, NULL },
    };

    init_events();
    play(talk, COUNT(talk));
    say("\r\nRING\r\n\r\nNOBODY\r\n\r\n+CMTI: \"SM\",1\r\n");
    loop(10000U, 100U);
    TEST_ASSERT_EQUAL_STRING("RING;+CMTI: \"SM\",1;", events);

    forget();
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, command("AT+CSQ", "OK"));
    TEST_ASSERT_EQUAL_STRING("+CSQ: 27,99", answer);
    loop(10000U, 100U);
    TEST_ASSERT_EQUAL_STRING("RING;+CMTI: \"SM\",3;+CREG: 1;", events);

    /* What has the name of the command is its answer, unless the table says more than the name. */
    forget();
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, command("AT+CREG?", "OK"));
    TEST_ASSERT_EQUAL_STRING("+CREG: 0,1", answer);
    TEST_ASSERT_EQUAL_STRING("RING;", events);
    forget();
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, command("AT+CGREG?", "OK"));
    TEST_ASSERT_EQUAL_STRING("+CGREG: 0,1", answer);
    TEST_ASSERT_EQUAL_STRING("+CREG: 5;", events);
    forget();
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, command("AT+CIPRXGET=4,0", "OK"));
    TEST_ASSERT_EQUAL_STRING("+CIPRXGET: 4,0,512", answer);
    TEST_ASSERT_EQUAL_STRING("+CIPRXGET: 1,0;", events);

    /* A name as long is another one, and before the data it is the same. */
    forget();
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, command("AT+COPS?", "OK"));
    TEST_ASSERT_EQUAL_STRING("+COPS: 0", answer);
    TEST_ASSERT_EQUAL_STRING("+CMTI: 7;", events);
    forget();
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_command_data(&modem, "AT+CREG=1", "x", 1U, "OK", answer,
                                                     sizeof(answer), SOON));
    TEST_ASSERT_EQUAL_STRING("+CREG: 5", answer);
    TEST_ASSERT_EQUAL_STRING("", events);

    /* A row for everything leaves the command its own. */
    atc_set_events(&modem, all);
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, command("AT+CREG?", "OK"));
    TEST_ASSERT_EQUAL_STRING("+CREG: 0,1", answer);
    TEST_ASSERT_EQUAL_STRING("RING;", events);
    atc_set_events(&modem, table);

    /* And what the command expects is the command's too. */
    forget();
    say_later(20000U, "RING\r\n");
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, command(NULL, "RING"));
    TEST_ASSERT_EQUAL_STRING("RING", answer);
    TEST_ASSERT_EQUAL_UINT32(0U, events_len);
}

/* Nothing that waits is thrown away by a command, and nothing old is taken for its answer. */
static void test_what_came_before_a_command(void)
{
    static const exchange_t talk[] = {
        { "AT+CSQ", "\r\n+CSQ: 27,99\r\n\r\nOK\r\n", 0U, NULL },
    };

    init_events();
    play(talk, COUNT(talk));
    say("\r\n+CSQ: 1,1\r\n\r\n+CMTI: \"SM\",3\r\n\r\nERROR\r\n\r\nOK\r\n");
    spend(6000U);
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, command("AT+CSQ", "OK"));
    TEST_ASSERT_EQUAL_STRING("+CSQ: 27,99", answer);
    TEST_ASSERT_EQUAL_STRING("+CMTI: \"SM\",3;", events);

    /* A command with data waits for its prompt only once it is out. */
    say(">");
    spend(200U);
    TEST_ASSERT_EQUAL(ATC_ERR_TIMEOUT, atc_command_data(&modem, "AT+D", "abc", 3U, "OK", answer, 10U,
                                                        20U));
    TEST_ASSERT_EQUAL_MEMORY("AT+D\r\n", &sent[sent_len - 6U], 6U);
}

/*
 * ****************************************************************************************************
 * Tests: raw bytes
 * ****************************************************************************************************
*/

/* One header for each kind of module, and bytes that look like everything else. */
static void test_raw_bytes_cut_at_every_place(void)
{
    static const char *const headers[] = {
        "+IPD,", "+IPD,0,", "+RECEIVE,0,", "+RECEIVE,0,", "+CIPRXGET: 2,0,", "+CIPRECVDATA:", "+IPD",
        "+QIURC: \"recv\",0,",
    };
    static const char *const ends[] = { ":", ":", "\r\n", ":\r\n", ",0\r\n", ",", "\r\n", "\r\n" };
    static const char        body[] = "\n\r\nOK\r\n+IPD,5:RING\r\nERROR\r\n>";

    for (uint32_t kind = 0U; kind < COUNT(headers); kind++)
    {
        char   text[120];
        char   expected[120];
        size_t len    = strlen(body);
        size_t header = (size_t)snprintf(text, sizeof(text), "%s%u%s", headers[kind], (unsigned)len,
                                         ends[kind]);
        size_t shown  = strcspn(text, "\r");
        size_t end    = header + len + (size_t)snprintf(&text[header], sizeof(text) - header,
                                                        "%s\r\nRING\r\n", body) - len;

        snprintf(expected, sizeof(expected), "%.*s<%s>;RING;", (int)shown, text, body);

        for (size_t cut = 0U; cut <= end; cut++)
        {
            setUp();
            init_events();

            /* The ring begins somewhere else each time. */
            say("+NOBODY: 123456789012345678901234567890123456789012345678901234567890\r\n");
            loop(8000U, 1000U);
            say_bytes(text, cut);
            spend((cut + 1U) * CHAR_US);
            (void)atc_process(&modem);
            say_bytes(&text[cut], end - cut);
            spend((end - cut + 1U) * CHAR_US);
            (void)atc_process(&modem);
            TEST_ASSERT_EQUAL_STRING(expected, events);
            TEST_ASSERT_EQUAL_UINT32(0U, modem.data.lost);
        }
    }
}

static void test_raw_bytes_of_every_size(void)
{
    static const uint16_t sizes[] = { 0U, 1U, 2U, RING - 1U, RING, RING + 1U, 1460U, 65535U };
    char                  text[40];

    for (uint32_t i = 0U; i < COUNT(sizes); i++)
    {
        uint32_t from;

        setUp();
        init_events();
        snprintf(text, sizeof(text), "+IPD,2,%u:", sizes[i]);
        say(text);

        for (uint32_t n = 0U; n < sizes[i]; n++)
        {
            say_byte((uint8_t)((n * 7U) + (n >> 8U)), 0U);
        }

        say("\r\nRING\r\n");
        loop((sizes[i] + 40U) * CHAR_US, 3000U);
        from = (uint32_t)strlen(text);
        TEST_ASSERT_EQUAL_UINT32(from + 1U + sizes[i] + 2U + 5U, events_len);
        TEST_ASSERT_EQUAL_MEMORY(text, events, from);

        for (uint32_t n = 0U; n < sizes[i]; n++)
        {
            TEST_ASSERT_EQUAL_HEX8((uint8_t)((n * 7U) + (n >> 8U)), events[from + 1U + n]);
        }

        TEST_ASSERT_EQUAL_MEMORY(">;RING;", &events[from + 1U + sizes[i]], 7U);
        TEST_ASSERT_EQUAL_UINT32(0U, modem.data.lost);
    }
}

/* What a 32 bit number of the module cannot say. */
static void test_headers_that_are_none(void)
{
    init_events();
    say("+IPD,:\r\n+IPD,5\r\n+IPD,-5:\r\n+IPD,5,1.2.3.4,80:\r\n+IPD,0,x:\r\nRING\r\n");
    loop(10000U, 100U);
    TEST_ASSERT_EQUAL_STRING("RING;", events);
}

/* Two headers with a line end after the first alone. A '\n' of the second one's bytes is a byte. */
static void test_bytes_that_begin_with_a_line_end(void)
{
    static const atc_event_t only[] = { { "+IPD,<len>:", on_any }, { NULL, NULL } };

    init_events();
    say("+IPD0\r\n+IPD,3:\nab+IPD2\n\n\n+IPD2\r\n\n\n");
    loop(10000U, 100U);
    TEST_ASSERT_EQUAL_STRING("+IPD0<>;+IPD,3:<\nab>;+IPD2<\n\n>;+IPD2<\n\n>;", events);
    atc_set_events(&modem, only);
    forget();
    say("+IPD,3:\nab");
    loop(10000U, 100U);
    TEST_ASSERT_EQUAL_STRING("+IPD,3:<\nab>;", events);
}

/* A packet that arrives in the middle of a command, and one a command asks for. */
static void test_raw_bytes_during_a_command(void)
{
    static const exchange_t talk[] = {
        { "AT+CSQ", "+IPD,4:OK\r\n+CSQ: 27,99\r\n+IPD,1,7:ERROR\r\n\r\nOK\r\n", 0U, NULL },
        { "AT+CIPRECVDATA=100", "+CIPRECVDATA:4,OK\r\n\r\nOK\r\n", 0U, NULL },
        { "AT+CIPRXGET=2,0,100", "\r\n+CIPRXGET: 2,0,4,0\r\nOK\r\n\r\nOK\r\n", 0U, NULL },
    };

    init_events();
    play(talk, COUNT(talk));
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, command("AT+CSQ", "OK"));
    TEST_ASSERT_EQUAL_STRING("+CSQ: 27,99", answer);
    TEST_ASSERT_EQUAL_STRING("+IPD,4:<OK\r\n>;+IPD,1,7:<ERROR\r\n>;", events);
    forget();
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, command("AT+CIPRECVDATA=100", "OK"));
    TEST_ASSERT_EQUAL_STRING("", answer);
    TEST_ASSERT_EQUAL_STRING("+CIPRECVDATA:4,<OK\r\n>;", events);
    forget();
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, command("AT+CIPRXGET=2,0,100", "OK"));
    TEST_ASSERT_EQUAL_STRING("+CIPRXGET: 2,0,4,0<OK\r\n>;", events);
}

/* A length nobody meant swallows what comes, until a command finds out. */
static void test_a_length_that_is_wrong(void)
{
    static const exchange_t talk[] = {
        { "AT", "\r\nOK\r\n", 0U, NULL },
    };

    init_events();
    play(talk, COUNT(talk));
    say("+IPD,4000000000:");
    loop(5000U, 100U);
    TEST_ASSERT_EQUAL(ATC_ERR_TIMEOUT, command("AT", "OK"));
    forget();
    say("RING\r\n");
    loop(5000U, 100U);
    TEST_ASSERT_EQUAL_STRING("RING;", events);
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, command("AT", "OK"));

    /* A header alone, the same. */
    say("+IPD,1:");
    loop(5000U, 100U);
    TEST_ASSERT_EQUAL(ATC_ERR_TIMEOUT, atc_command(&modem, "ATX", "OK", NULL, 0U, 10U));
    forget();
    say("RING\r\n");
    loop(5000U, 100U);
    TEST_ASSERT_EQUAL_STRING("RING;", events);
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, command("AT", "OK"));

    /* A line half way in is not given up. */
    say_later(8000U, "RI");
    say_later(20000U, "NG\r\n");
    forget();
    TEST_ASSERT_EQUAL(ATC_ERR_TIMEOUT, atc_command(&modem, "ATX", "OK", NULL, 0U, 10U));
    loop(20000U, 100U);
    TEST_ASSERT_EQUAL_STRING("RING;", events);
}

/*
 * ****************************************************************************************************
 * Tests: no more than a wire
 * ****************************************************************************************************
*/

/* What is right behind the CONNECT or the prompt goes to the handler, however it is cut. */
static void test_a_wire(void)
{
#define BEHIND  "\n\r\nOK\r\nERROR\r\nRING\r\n+IPD,3:abc>>@ \r\r\n\x01\xFF"

    static const exchange_t talk[] = {
        { "ATD*99#", "\r\nRING\r\nCONNECT 115200\r\n" BEHIND, 0U, NULL },
        { "ATO", "\nCONNECT\n" BEHIND, 0U, NULL },
        { "AT+CIPSEND", "\r\nOK\r\n\r\n>" BEHIND, 0U, NULL },
        { "AT+SEND", "OK\r>" BEHIND, 0U, NULL },
        { "AT", "\r\nOK\r\n", 0U, NULL },
    };
    static const char *const expect[] = { "CONNECT<rate>", "CONNECT<rate>", ">", ">" };

    for (uint32_t i = 0U; i < 300U; i++)
    {
        setUp();
        init_events();
        play(talk, COUNT(talk));
        TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_command_nb(&modem, talk[i % 4U].command, expect[i % 4U],
                                                       answer, sizeof(answer), SOON));
        TEST_ASSERT_EQUAL(ATC_ERR_BUSY, atc_raw(&modem, on_raw));
        TEST_ASSERT_EQUAL(ATC_ERR_NONE, finish(20U + (i * 9U)));
        TEST_ASSERT_EQUAL_STRING(((i % 4U) == 0U) ? "RING;" : "", events);
        TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_raw(&modem, on_raw));
        loop(6000U, 1U + (i * 7U));
        TEST_ASSERT_EQUAL_STRING(BEHIND, raw);

        /* An answer would go to the handler, so nobody may ask. */
        TEST_ASSERT_EQUAL(ATC_ERR_BUSY, command("AT", "OK"));
        TEST_ASSERT_EQUAL(ATC_ERR_BUSY, atc_command_nb(&modem, "AT", "OK", NULL, 0U, SOON));

        sent_len = 0U;
        TEST_ASSERT_EQUAL(ATC_ERR_INVALID, atc_write_data(&modem, "x", 0U));
        TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_write_data(&modem, "\0AT\r\n\xFF", 6U));
        TEST_ASSERT_EQUAL_UINT32(6U, sent_len);
        TEST_ASSERT_EQUAL_MEMORY("\0AT\r\n\xFF", sent, 6U);

        /* And back to lines. */
        events_len = 0U;
        say("the end\r\n");
        loop(3000U, 100U);
        TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_raw(&modem, NULL));
        say("RING\r\n");
        loop(3000U, 100U);
        TEST_ASSERT_EQUAL_STRING(BEHIND "the end\r\n", raw);
        TEST_ASSERT_EQUAL_STRING("RING;", events);
        heard_len = 0U;
        TEST_ASSERT_EQUAL(ATC_ERR_NONE, command("AT", "OK"));
        TEST_ASSERT_EQUAL_UINT32(0U, modem.data.lost);
    }
}

/* From the middle of a line, and of a packet. Half a line is none afterwards. */
static void test_a_wire_from_the_middle(void)
{
    init_events();
    say("+IPD,100:abc");
    loop(3000U, 100U);
    TEST_ASSERT_EQUAL_STRING("+IPD,100:<abc", events);
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_raw(&modem, on_raw));
    say("def");
    loop(3000U, 100U);
    TEST_ASSERT_EQUAL_STRING("def", raw);
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_raw(&modem, NULL));
    forget();
    say("RING\r\nxx");
    loop(3000U, 100U);
    TEST_ASSERT_EQUAL_STRING("RING;", events);
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_raw(&modem, on_raw));
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_raw(&modem, NULL));
    say("RING\r\n");
    loop(3000U, 100U);
    TEST_ASSERT_EQUAL_STRING("RING;RING;", events);
}

/* What is lost is counted, and the rest goes on to the handler. So it does after a sleep. */
static void test_a_wire_with_a_hole(void)
{
    init_events();
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_raw(&modem, on_raw));

    for (uint32_t i = 0U; i <= RING; i++)
    {
        say("x");
    }

    spend((RING + 3U) * CHAR_US);
    (void)atc_process(&modem);
    TEST_ASSERT_EQUAL_UINT32(1U, modem.data.lost);
    say("RING\r\n");
    loop(3000U, 100U);
    TEST_ASSERT_EQUAL_STRING("RING\r\n", raw);
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_stop(&modem));
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_start(&modem));
    say("RING\r\n");
    loop(3000U, 100U);
    TEST_ASSERT_EQUAL_STRING("RING\r\nRING\r\n", raw);
    TEST_ASSERT_EQUAL_STRING("", events);

    /* A new start is one with lines. */
    init_events();
    say("RING\r\n");
    loop(3000U, 100U);
    TEST_ASSERT_EQUAL_STRING("RING;", events);
}

/*
 * ****************************************************************************************************
 * Tests: bytes that are lost
 * ****************************************************************************************************
*/

/* Lines with a number in them, then a loop that was away. Either all are there, or it says so, and
   none is ever made of two. */
static void test_a_loop_that_comes_too_late(void)
{
    uint32_t whole = 0U;
    uint32_t less  = 0U;

    for (uint32_t late = 1U; late < 60U; late++)
    {
        uint32_t lines    = late;
        uint32_t next     = 0U;
        uint32_t expected = 0U;
        char     text[20];

        setUp();
        seed = late;
        init_events();

        for (uint32_t i = 0U; i < random_below(9U); i++)
        {
            say("x");
            loop(100U, 100U);
        }

        say("\r\n");
        loop(300U, 100U);

        for (uint32_t i = 0U; i < lines; i++)
        {
            snprintf(text, sizeof(text), "+CMTI: %04u\r\n", (unsigned)i);
            say(text);
        }

        spend(lines * 13U * CHAR_US);
        loop(500U, 100U);

        /* One more for the case of a line cut in two, and one to see that it goes on. */
        say("\r\n+CMTI: 9999\r\n");
        loop(3000U, 100U);

        while (next < events_len)
        {
            uint32_t number;

            TEST_ASSERT_EQUAL_MEMORY("+CMTI: ", &events[next], 7U);
            TEST_ASSERT_EQUAL(';', events[next + 11U]);
            number = (uint32_t)strtoul(&events[next + 7U], NULL, 10);
            TEST_ASSERT_TRUE((number >= expected) && ((number < lines) || (number == 9999U)));
            expected = number + 1U;
            next += 12U;
        }

        TEST_ASSERT_EQUAL_UINT32(10000U, expected);

        if (modem.data.lost == 0U)
        {
            TEST_ASSERT_EQUAL_UINT32((lines + 1U) * 12U, events_len);
            whole++;
        }
        else
        {
            TEST_ASSERT_TRUE((lines * 13U) >= RING);
            TEST_ASSERT_EQUAL_UINT32(1U, modem.data.lost);
            less++;
        }
    }

    /* Nine lines are 117 bytes, and ten are 130. */
    TEST_ASSERT_EQUAL_UINT32(9U, whole);
    TEST_ASSERT_EQUAL_UINT32(50U, less);
}

static void test_an_answer_with_a_hole(void)
{
    static char       reply[600];
    static exchange_t talk[] = {
        { "AT+LIST", reply, 0U, NULL },
        { "AT", "\r\nOK\r\n", 0U, NULL },
        { "AT+A", "\r\n+A: 1\r\nOK\r\n", 0U, NULL },
    };

    init();
    play(talk, COUNT(talk));
    memset(reply, 'a', 500U);
    strcpy(&reply[500], "\r\nOK\r\n");

    /* The end arrives, but not all that was before it. */
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_command_nb(&modem, "AT+LIST", "OK", answer, sizeof(answer),
                                                   SOON));
    loop(10000U, 100U);
    spend(30000U);
    TEST_ASSERT_EQUAL(ATC_ERR_LOST, finish(100U));
    TEST_ASSERT_EQUAL_UINT32(1U, modem.data.lost);

    /* The end itself is gone: the time runs out, and that is why. */
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_command_nb(&modem, "AT+LIST", "OK", answer, sizeof(answer),
                                                   SOON));
    loop(10000U, 100U);
    spend(60000U);
    TEST_ASSERT_EQUAL(ATC_ERR_LOST, finish(100U));

    /* An error is one, with a hole or without. */
    strcpy(&reply[500], "\r\nERROR\r\n");
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_command_nb(&modem, "AT+LIST", "OK", answer, sizeof(answer),
                                                   SOON));
    loop(10000U, 100U);
    spend(30000U);
    TEST_ASSERT_EQUAL(ATC_ERR_ERROR, finish(100U));

    /* What was lost before a command is no fault of its answer. */
    say(reply);
    spend(50000U);
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, command("AT", "OK"));
    TEST_ASSERT_EQUAL_UINT32(4U, modem.data.lost);

    /* Nor is a line that was too long already. */
    say(reply);
    loop(20000U, 100U);
    spend(50000U);
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, command("AT+A", "OK"));
    TEST_ASSERT_EQUAL_STRING("+A: 1", answer);
}

/* A handler so slow that the DMA writes over the bytes it has. */
static void test_a_handler_that_is_too_slow(void)
{
    init_events();
    say("+IPD,400:");

    for (uint32_t i = 0U; i < 400U; i++)
    {
        say_byte('a', 0U);
    }

    loop(3000U, 100U);
    spend(1000U);
    handler_us = 20000U;
    (void)atc_process(&modem);
    TEST_ASSERT_EQUAL_UINT32(1U, modem.data.lost);
    handler_us = 0U;
    loop(40000U, 100U);
    forget();
    say("\r\nRING\r\n");
    loop(3000U, 100U);
    TEST_ASSERT_EQUAL_STRING("RING;", events);

    /* The same after a line. What came first is still given. */
    forget();
    say("RING\r\n+CMTI: 1\r\n");
    spend(3000U);
    say(".........................................................................................."
        "........................................................................\r\n+CMTI: 2\r\n");
    handler_us = 20000U;
    (void)atc_process(&modem);
    handler_us = 0U;
    loop(3000U, 100U);
    TEST_ASSERT_EQUAL_UINT32(2U, modem.data.lost);
    TEST_ASSERT_EQUAL_MEMORY("RING;", events, 5U);
    TEST_ASSERT_NULL(strstr(events, "+CMTI: 1"));
}

/* The interrupt not handed on. A circular DMA goes on all the same. */
static void test_without_the_interrupt(void)
{
    init_events();
    rx_irq = false;

    for (uint32_t i = 0U; i < 100U; i++)
    {
        say("RING\r\n");
        loop(1000U, 100U);
    }

    /* Anything else stops whenever the line is quiet, and is started again from the loop. */
    TEST_ASSERT_EQUAL_UINT32(500U, events_len);
    TEST_ASSERT_EQUAL_UINT32(goes_round() ? 0U : 100U, modem.data.lost);
}

/* A program that sleeps until the interrupt wakes it, and has nothing else to do that for. */
static void test_a_loop_that_sleeps(void)
{
    init_events();

    for (uint32_t i = 0U; i < 300U; i++)
    {
        uint32_t lines    = 1U + random_below(((i % 10U) == 0U) ? 60U : 4U);
        uint32_t expected = events_len + (lines * 5U);

        for (uint32_t n = 0U; n < lines; n++)
        {
            say("RING\r\n");
        }

        while (events_len < expected)
        {
            uint32_t before = woken;

            for (uint32_t us = 0U; (us < 10000U) && (woken == before); us += 10U)
            {
                spend(10U);
            }

            TEST_ASSERT_TRUE(woken != before);
            (void)atc_process(&modem);
        }

        TEST_ASSERT_EQUAL_UINT32(expected, events_len);
        spend(random_below(2000U));
    }

    TEST_ASSERT_EQUAL_UINT32(0U, modem.data.lost);
}

/* The last byte of a message and the quiet after it come while no interrupt is let. Often the
   memory ends right there. */
static void test_two_interrupts_at_once(void)
{
    char text[RING + 1U];

    for (uint32_t order = 0U; order < 2U; order++)
    {
        setUp();
        init_events();
        dma_first = (order == 0U);

        for (uint32_t i = 0U; i < 200U; i++)
        {
            uint32_t len = 8U + random_below(20U);
            uint32_t end = RING - (coming_in % RING);

            len = ((end >= 8U) && (end <= 60U)) ? end : len;
            memset(text, 'x', len);
            memcpy(text, "+CMTI:", 6U);
            memcpy(&text[len - 2U], "\r\n", 3U);
            forget();
            say(text);
            spend((len - 1U) * CHAR_US);
            primask = 1U;
            spend(1U + (CHAR_US * (1U + random_below(3U))));
            __set_PRIMASK(0U);
            loop(200U, 50U);
            text[len - 2U] = ';';
            text[len - 1U] = '\0';
            TEST_ASSERT_EQUAL_STRING(text, events);
        }

        TEST_ASSERT_EQUAL_UINT32(0U, modem.data.lost);
    }
}

/* The interrupts are off for longer than a byte takes. A DMA does not mind. */
static void test_an_overrun(void)
{
    init_events();
    say("RING\r\nRING\r\n");
    spend(3U * CHAR_US);
    primask = 1U;
    spend(4U * CHAR_US);
    __set_PRIMASK(0U);
    loop(2000U, 100U);
    TEST_ASSERT_EQUAL_UINT32(by_interrupt() ? 1U : 0U, modem.data.lost);
    forget();
    say("\r\nRING\r\n");
    loop(2000U, 100U);
    TEST_ASSERT_EQUAL_STRING("RING;", events);
    TEST_ASSERT_EQUAL_UINT32(by_interrupt() ? 1U : 0U, modem.data.lost);
}

/* The line goes quiet while the HAL begins to send, and has its handle locked. */
static void test_quiet_while_it_sends(void)
{
    for (uint32_t before = 0U; before < 12U; before++)
    {
        setUp();
        init_events();
        say("RING\r\n");
        spend((7U * CHAR_US) - before);
        TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_write(&modem, "x"));
        say("RING\r\n");
        loop(2000U, 100U);
        TEST_ASSERT_EQUAL_STRING("RING;RING;", events);
        TEST_ASSERT_EQUAL_UINT32(0U, modem.data.lost);
    }
}

/* A DMA that stopped, as the HAL leaves it when the DMA itself fails, and a HAL that is busy. */
static void test_a_reception_that_stopped(void)
{
    init_events();
    say("RI");
    loop(1000U, 100U);
    uart.RxState = HAL_UART_STATE_READY;
    rx_refused   = true;
    (void)atc_process(&modem);
    TEST_ASSERT_EQUAL_UINT32(1U, modem.data.lost);
    TEST_ASSERT_EQUAL_HEX32(HAL_UART_STATE_READY, uart.RxState);
    rx_refused = false;
    (void)atc_process(&modem);
    TEST_ASSERT_EQUAL_UINT32(2U, modem.data.lost);
    TEST_ASSERT_EQUAL_HEX32(HAL_UART_STATE_BUSY_RX, uart.RxState);
    TEST_ASSERT_FALSE(error_it || parity_it);
    say("RING\r\n");
    loop(1000U, 100U);
    TEST_ASSERT_EQUAL_STRING("RING;", events);
    forget();
    say("RING\r\n");
    loop(1000U, 100U);
    TEST_ASSERT_EQUAL_STRING("RING;", events);
    TEST_ASSERT_EQUAL_UINT32(2U, modem.data.lost);

    /* In an interrupt with the others off, they stay off. */
    uart.RxState = HAL_UART_STATE_READY;
    primask      = 1U;
    atc_irq(&modem, 1U);
    TEST_ASSERT_EQUAL_UINT32(1U, primask);
    TEST_ASSERT_EQUAL_HEX32(HAL_UART_STATE_BUSY_RX, uart.RxState);
    primask = 0U;
}

static void test_noise(void)
{
    init_events();

    for (uint32_t i = 0U; i < 100U; i++)
    {
        say_byte(0xF0U, 0U);
        coming_noisy[coming_in - 1U] = true;
        say("\r\nRING\r\n");
        loop(1000U, 100U);
    }

    TEST_ASSERT_EQUAL_UINT32(500U, events_len);
    TEST_ASSERT_EQUAL_UINT32(0U, modem.data.lost);
}

/* The DMA comes to the end of its memory while the reader looks, at any microsecond of it. */
static void test_the_end_of_the_memory_at_any_time(void)
{
    for (uint32_t shift = 0U; shift < 100U; shift++)
    {
        setUp();
        now += shift;
        init_events();

        for (uint32_t i = 0U; i < 60U; i++)
        {
            say("RING\r\n");
        }

        loop(60U * 6U * CHAR_US, 1U + (shift % 9U));
        TEST_ASSERT_EQUAL_UINT32(300U, events_len);
        TEST_ASSERT_EQUAL_UINT32(0U, modem.data.lost);
    }
}

/*
 * ****************************************************************************************************
 * Tests: handlers, and a device that is the module itself
 * ****************************************************************************************************
*/

static uint32_t handled;

static void call_everything(void)
{
    bool job = (modem.priv.step >= 2U);

    handled++;
    TEST_ASSERT_EQUAL(ATC_ERR_BUSY, atc_command_nb(&modem, "AT", "OK", NULL, 0U, SOON));
    TEST_ASSERT_EQUAL(ATC_ERR_BUSY, atc_command(&modem, "AT", "OK", NULL, 0U, SOON));
    TEST_ASSERT_EQUAL(ATC_ERR_BUSY, atc_process(&modem));
    TEST_ASSERT_EQUAL(ATC_ERR_BUSY, atc_stop(&modem));
    TEST_ASSERT_EQUAL(ATC_ERR_INVALID, atc_start(&modem));
    TEST_ASSERT_EQUAL(ATC_ERR_BUSY, atc_raw(&modem, on_any));
    TEST_ASSERT_EQUAL(job ? ATC_ERR_BUSY : ATC_ERR_NONE, atc_write(&modem, "!"));
}

static void test_calls_from_a_handler(void)
{
    static const exchange_t talk[] = {
        { "AT+CSQ", "\r\nRING\r\n+CSQ: 1,1\r\nOK\r\n", 0U, NULL },
    };

    init_events();
    play(talk, COUNT(talk));
    handled    = 0U;
    in_handler = call_everything;
    say("RING\r\n");
    loop(5000U, 100U);
    TEST_ASSERT_EQUAL_UINT32(1U, handled);
    TEST_ASSERT_EQUAL_UINT32(1U, sent_len);
    heard_len = 0U;
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_command(&modem, "AT+CSQ", "OK", answer, 100U, 1000U));
    TEST_ASSERT_EQUAL_STRING("+CSQ: 1,1", answer);
    TEST_ASSERT_EQUAL_UINT32(2U, handled);
    TEST_ASSERT_EQUAL_UINT32(9U, sent_len);
}

static void on_led(atc_t *handle, const atc_message_t *message)
{
    TEST_ASSERT_EQUAL(ATC_ERR_NONE,
                      atc_write(handle, (strcmp(message->line, "AT+LED=1") == 0) ? "\r\nOK\r\n"
                                                                                : "\r\nERROR\r\n"));
}

static void on_unknown(atc_t *handle, const atc_message_t *message)
{
    (void)message;
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_write(handle, "\r\nWHAT\r\n"));
}

static void test_a_device_that_answers(void)
{
    static const atc_event_t slave[] = {
        { "AT+LED=<state>", on_led },
        { "<any>", on_unknown },
        { NULL, NULL },
    };

    init();
    atc_set_events(&modem, slave);
    say("AT+LED=1\r");
    loop(5000U, 100U);
    say("AT+LED=7\r\n");
    loop(5000U, 100U);
    say("HELLO\n");
    loop(5000U, 100U);
    TEST_ASSERT_EQUAL_UINT32(23U, sent_len);
    TEST_ASSERT_EQUAL_MEMORY("\r\nOK\r\n\r\nERROR\r\n\r\nWHAT\r\n", sent, 23U);
}

/* The text is on the wire when atc_write() is back, so it may have been a local one. */
static void test_a_text_is_out(void)
{
    char text[] = "+++";

    init();
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_write(&modem, text));
    TEST_ASSERT_EQUAL_UINT32(3U, sent_len);
    TEST_ASSERT_EQUAL_MEMORY("+++", sent, 3U);
    TEST_ASSERT_EQUAL_HEX32(HAL_UART_STATE_READY, uart.gState);
    TEST_ASSERT_TRUE(pauses > 0U);
    TEST_ASSERT_EQUAL_UINT32(1U, tx_aborts);
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_process(&modem));
}

/*
 * ****************************************************************************************************
 * Tests: jobs and threads
 * ****************************************************************************************************
*/

static void test_a_job_step_by_step(void)
{
    static const exchange_t talk[] = {
        { "AT+CSQ", "\r\n+CSQ: 27,99\r\n\r\nOK\r\n", 0U, NULL },
    };
    uint64_t start;

    init();
    play(talk, COUNT(talk));
    start = now;
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_command_nb(&modem, "AT+CSQ", "OK", answer, 100U, SOON));
    TEST_ASSERT_EQUAL_STRING("", answer);
    TEST_ASSERT_EQUAL(ATC_ERR_BUSY, atc_process(&modem));
    TEST_ASSERT_TRUE((now - start) < 50U);

    /* All others are told to come later, and disturb nothing. */
    TEST_ASSERT_EQUAL(ATC_ERR_BUSY, atc_command_nb(&modem, "AT+X", "OK", answer, 1U, SOON));
    TEST_ASSERT_EQUAL(ATC_ERR_BUSY, atc_command(&modem, "AT+X", "OK", answer, 1U, SOON));
    TEST_ASSERT_EQUAL(ATC_ERR_BUSY,
                      atc_command_data(&modem, "AT+X", "x", 1U, "OK", answer, 1U, SOON));
    TEST_ASSERT_EQUAL(ATC_ERR_BUSY,
                      atc_command_data_nb(&modem, "AT+X", "x", 1U, "OK", answer, 1U, SOON));
    TEST_ASSERT_EQUAL(ATC_ERR_BUSY, atc_write(&modem, "x"));
    TEST_ASSERT_EQUAL(ATC_ERR_BUSY, atc_stop(&modem));

    TEST_ASSERT_EQUAL(ATC_ERR_NONE, finish(500U));
    TEST_ASSERT_EQUAL_STRING("+CSQ: 27,99", answer);
    TEST_ASSERT_EQUAL_UINT32(8U, sent_len);
    TEST_ASSERT_EQUAL_UINT32(0U, pauses);

    /* The same again until the next one. */
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_process(&modem));
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_command_nb(&modem, "AT+X", "OK", answer, 1U, 10U));
    TEST_ASSERT_EQUAL(ATC_ERR_TIMEOUT, finish(500U));
    TEST_ASSERT_EQUAL(ATC_ERR_TIMEOUT, atc_process(&modem));
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_write(&modem, "x"));
    TEST_ASSERT_EQUAL(ATC_ERR_TIMEOUT, atc_process(&modem));
}

/* A command that has ended is not waited for. */
static void nobody_waits(void)
{
    TEST_FAIL_MESSAGE("waits for a command that has ended");
}

/* Another thread begins atc_write() before the call has looked how its command ended. */
static void test_another_thread_writes(void)
{
    static const exchange_t talk[] = {
        { "AT", "\r\nOK\r\n", 0U, NULL },
        { "AT+X", "\r\nERROR\r\n", 0U, NULL },
    };

    init();
    play(talk, COUNT(talk));
    write_begins = true;

    /* Those that end before they begin. */
    other_thread = nobody_waits;
    tx_refused   = 1U;
    TEST_ASSERT_EQUAL(ATC_ERR_UART, command("AT", "OK"));
    modem.priv.step = 0U;
    TEST_ASSERT_EQUAL(ATC_ERR_INVALID, command("", "OK"));
    modem.priv.step = 0U;
    TEST_ASSERT_EQUAL(ATC_ERR_INVALID,
                      atc_command_data(&modem, "AT", "x", 0U, "OK", NULL, 0U, SOON));
    modem.priv.step = 0U;
    tx_refused      = 1U;
    TEST_ASSERT_EQUAL(ATC_ERR_UART, atc_command_nb(&modem, "AT", "OK", answer, 10U, SOON));
    modem.priv.step = 0U;

    /* And those the module answers. */
    other_thread = NULL;
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, command("AT", "OK"));
    modem.priv.step = 0U;
    TEST_ASSERT_EQUAL(ATC_ERR_ERROR, command("AT+X", "OK"));
    modem.priv.step = 0U;
}

/* What another thread gets while one waits. */
static void disturb(void)
{
    if (modem.priv.step != 0U)
    {
        handled++;
        TEST_ASSERT_TRUE(mutex_held);
        TEST_ASSERT_EQUAL(ATC_ERR_BUSY, atc_process(&modem));
        TEST_ASSERT_EQUAL(ATC_ERR_BUSY, atc_command_nb(&modem, "AT+X", "OK", answer, 1U, SOON));
        TEST_ASSERT_EQUAL(ATC_ERR_BUSY, atc_write(&modem, "x"));
        TEST_ASSERT_EQUAL(ATC_ERR_BUSY, atc_stop(&modem));
    }
}

static void test_another_thread(void)
{
    static const exchange_t talk[] = {
        { "AT+CSQ", "\r\n+CSQ: 27,99\r\n\r\nOK\r\n", 0U, NULL },
    };

    init();
    play(talk, COUNT(talk));
    handled      = 0U;
    other_thread = disturb;
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, command("AT+CSQ", "OK"));
    TEST_ASSERT_EQUAL_STRING("+CSQ: 27,99", answer);
    TEST_ASSERT_TRUE(handled > 1U);
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_process(&modem));
}

/* Another thread is in the middle of atc_process(), with a handler that takes a while. */
static uint64_t given_back;

static void give_back(void)
{
    if (now >= given_back)
    {
        modem.priv.claimed = false;
        other_thread       = NULL;
    }
}

static void test_another_thread_reads(void)
{
    static const exchange_t talk[] = {
        { "AT", "\r\nOK\r\n", 0U, NULL },
    };
    uint64_t start;

    init();
    play(talk, COUNT(talk));
    modem.priv.claimed = true;
    given_back         = now + 50000U;
    other_thread       = give_back;
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, command("AT", "OK"));

    /* One that never does is a handler, and that gets an answer. */
    modem.priv.claimed = true;
    start              = now;
    TEST_ASSERT_EQUAL(ATC_ERR_BUSY, command("AT", "OK"));
    TEST_ASSERT_UINT32_WITHIN(1500U, 101000U, (uint32_t)(now - start));
    TEST_ASSERT_TRUE(modem.priv.claimed);
    TEST_ASSERT_EQUAL(ATC_ERR_BUSY, atc_command_nb(&modem, "AT", "OK", NULL, 0U, SOON));
    TEST_ASSERT_EQUAL(ATC_ERR_BUSY, atc_process(&modem));
    TEST_ASSERT_EQUAL(ATC_ERR_BUSY, atc_stop(&modem));
    TEST_ASSERT_TRUE(modem.priv.claimed);
    modem.priv.claimed = false;
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, command("AT", "OK"));

    TEST_ASSERT_EQUAL_UINT32(8U, sent_len);
}

static void claim(void)
{
    modem.priv.claimed = true;
}

static void stop(void)
{
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_stop(&modem));
}

/* While a call waits for the mutex, everything can change. */
static void test_a_wait_for_the_mutex(void)
{
    init();
    on_lock = claim;
    TEST_ASSERT_EQUAL(ATC_ERR_BUSY, command("AT", "OK"));
    modem.priv.claimed = false;
    on_lock            = stop;
    TEST_ASSERT_EQUAL(ATC_ERR_INVALID, command("AT", "OK"));
    TEST_ASSERT_FALSE(modem.priv.claimed);
    TEST_ASSERT_EQUAL_UINT32(0U, sent_len);
}

static void test_a_mutex_that_fails(void)
{
    init();
    lock_answer = OSAL_ERR_MUTEX;
    TEST_ASSERT_EQUAL(ATC_ERR_MUTEX, command("AT", "OK"));
    lock_answer = OSAL_ERR_NONE;
    TEST_ASSERT_EQUAL_UINT32(0U, sent_len);
    TEST_ASSERT_EQUAL(ATC_ERR_TIMEOUT, command("AT", "OK"));
}

static void test_stop_and_start(void)
{
    static const exchange_t talk[] = {
        { "AT", "\r\nOK\r\n", 0U, NULL },
    };

    init_events();
    play(talk, COUNT(talk));
    TEST_ASSERT_EQUAL(ATC_ERR_INVALID, atc_start(&modem));
    say("RI");
    loop(1000U, 100U);
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_stop(&modem));
    TEST_ASSERT_EQUAL_UINT32(2U, aborts);
    refused();
    say("NG\r\nRING\r\n");
    spend(5000U);

    mutex_made = false;
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_start(&modem));
    TEST_ASSERT_FALSE(mutex_made);
    mutex_made = true;
    TEST_ASSERT_EQUAL_HEX32(HAL_UART_STATE_BUSY_RX, uart.RxState);
    say("NG\r\nRING\r\n");
    loop(5000U, 100U);
    TEST_ASSERT_EQUAL_STRING("RING;", events);
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, command("AT", "OK"));
    TEST_ASSERT_EQUAL_UINT32(0U, modem.data.lost);

    /* From the middle of the memory, and of raw bytes. */
    say("+IPD,100:abc");
    loop(5000U, 100U);
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_stop(&modem));
    TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_start(&modem));
    forget();
    say("RING\r\n");
    loop(5000U, 100U);
    TEST_ASSERT_EQUAL_STRING("RING;", events);
    TEST_ASSERT_EQUAL_UINT32(0U, modem.data.lost);
}

/*
 * ****************************************************************************************************
 * Tests: everything at once
 * ****************************************************************************************************
*/

static void test_all_that_was_on_the_wire_is_traced(void)
{
    static const exchange_t talk[] = {
        { "AT+CSQ", "\r\n+CSQ: 27,99\r\n\r\nOK\r\n", 0U, NULL },
        { "AT+D", "\r\n>", 3U, "\r\nOK\r\n" },
    };

    init_events();
    play(talk, COUNT(talk));

    for (uint32_t i = 0U; i < 50U; i++)
    {
        say("RING\r\n+IPD,3:abc");
        TEST_ASSERT_EQUAL(ATC_ERR_NONE, command("AT+CSQ", "OK"));
        TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_command_data(&modem, "AT+D", "abc", 3U, "OK", NULL, 0U,
                                                         SOON));
        TEST_ASSERT_EQUAL(ATC_ERR_NONE, atc_write(&modem, "\r\n"));
    }

    loop(5000U, 100U);
    TEST_ASSERT_EQUAL_UINT32(sent_len, traced_out_len);
    TEST_ASSERT_EQUAL_MEMORY(sent, traced_out, sent_len);
    TEST_ASSERT_EQUAL_UINT32(coming_in, traced_in_len);
    TEST_ASSERT_EQUAL_MEMORY(coming, traced_in, coming_in);
}

/* Commands with a number, and an answer that has it, among events and packets that never end. */
static void test_anything(void)
{
    static char expected[400000];
    static char reply[2][80];
    static char asked[2][20];
    uint32_t    expected_len = 0U;
    exchange_t  talk[2];

    for (uint32_t round = 1U; round <= 40U; round++)
    {
        setUp();
        seed         = round * 7919U;
        expected_len = 0U;
        init_events();
        echo = (random_below(2U) == 0U);

        for (uint32_t i = 0U; i < 40U; i++)
        {
            const bool with_data = (random_below(3U) == 0U);
            char       wanted_line[30];
            atc_err_t  err;

            /* What comes by itself. */
            for (uint32_t n = random_below(4U); n > 0U; n--)
            {
                if (random_below(2U) == 0U)
                {
                    char text[40];

                    snprintf(text, sizeof(text), "+CMTI: %u", (unsigned)random_below(60000U));
                    say(text);
                    say("\r\n");
                    expected_len += (uint32_t)snprintf(&expected[expected_len], 60U, "%s;", text);
                }
                else
                {
                    uint32_t len = random_below(200U);
                    char     text[40];

                    snprintf(text, sizeof(text), "+IPD,%u,%u:", (unsigned)random_below(5U),
                             (unsigned)len);
                    say(text);
                    expected_len += (uint32_t)snprintf(&expected[expected_len], 60U, "%s<", text);

                    for (; len > 0U; len--)
                    {
                        uint8_t byte = (uint8_t)random_below(256U);

                        say_byte(byte, 0U);
                        expected[expected_len++] = (char)byte;
                    }

                    expected[expected_len++] = '>';
                    expected[expected_len++] = ';';
                }
            }

            snprintf(asked[0], sizeof(asked[0]), "AT+N=%u", (unsigned)i);
            snprintf(wanted_line, sizeof(wanted_line), "+N: %u", (unsigned)i);
            snprintf(reply[0], sizeof(reply[0]), with_data ? "\r\nOK\r\n\r\n> " : "\r\n%s\r\nOK\r\n",
                     wanted_line);
            snprintf(reply[1], sizeof(reply[1]), "\r\n%s\r\nSEND OK\r\n", wanted_line);
            talk[0].command = asked[0];
            talk[0].reply   = reply[0];
            talk[0].data    = with_data ? 7U : 0U;
            talk[0].after   = reply[1];
            play(talk, 1U);
            latency = random_below(5000U);

            if (random_below(2U) == 0U)
            {
                err = with_data ? atc_command_data(&modem, asked[0], "\r\nAT\r\n\x1A", 7U, "SEND OK",
                                                   answer, sizeof(answer), 1000U)
                                : atc_command(&modem, asked[0], "OK", answer, sizeof(answer), 1000U);
            }
            else
            {
                err = with_data ? atc_command_data_nb(&modem, asked[0], "\r\nAT\r\n\x1A", 7U, "SEND OK",
                                                      answer, sizeof(answer), 1000U)
                                : atc_command_nb(&modem, asked[0], "OK", answer, sizeof(answer), 1000U);
                TEST_ASSERT_EQUAL(ATC_ERR_NONE, err);
                err = finish(1U + random_below(9000U));
            }

            TEST_ASSERT_EQUAL(ATC_ERR_NONE, err);
            strcat(wanted_line, with_data ? "\nSEND OK" : "");
            TEST_ASSERT_EQUAL_STRING(wanted_line, answer);
        }

        loop(100000U, 5000U);
        TEST_ASSERT_EQUAL_UINT32(expected_len, events_len);
        TEST_ASSERT_EQUAL_MEMORY(expected, events, expected_len);
        TEST_ASSERT_EQUAL_UINT32(0U, modem.data.lost);
    }
}

/*
 * ****************************************************************************************************
 * Main
 * ****************************************************************************************************
*/

int main(void)
{
    UNITY_BEGIN();

    for (config = 0U; config < 6U; config++)
    {
        RUN_TEST(test_null_pointers);
        RUN_TEST(test_init_looks_at_what_it_is_given);
        RUN_TEST(test_init_starts_to_receive);
        RUN_TEST(test_the_smallest_memory);
        RUN_TEST(test_a_command_and_its_answer);
        RUN_TEST(test_the_ends_of_lines);
        RUN_TEST(test_the_module_says_no);
        RUN_TEST(test_what_is_expected);
        RUN_TEST(test_the_first_line_counts);
        RUN_TEST(test_the_echo);
        RUN_TEST(test_the_room_for_an_answer);
        RUN_TEST(test_a_line_that_is_too_long);
        RUN_TEST(test_a_wait_without_a_command);
        RUN_TEST(test_data_after_every_prompt);
        RUN_TEST(test_data_that_is_not_taken);
        RUN_TEST(test_arguments_that_do_not_fit);
        RUN_TEST(test_a_module_that_does_not_answer);
        RUN_TEST(test_an_answer_at_the_last_moment);
        RUN_TEST(test_a_loop_that_is_slow);
        RUN_TEST(test_the_time_of_long_data);
        RUN_TEST(test_a_uart_that_refuses);
        RUN_TEST(test_a_uart_that_hangs);
        RUN_TEST(test_lines_that_fit_a_pattern);
        RUN_TEST(test_events_with_and_without_a_command);
        RUN_TEST(test_what_came_before_a_command);
        RUN_TEST(test_raw_bytes_cut_at_every_place);
        RUN_TEST(test_raw_bytes_of_every_size);
        RUN_TEST(test_headers_that_are_none);
        RUN_TEST(test_bytes_that_begin_with_a_line_end);
        RUN_TEST(test_raw_bytes_during_a_command);
        RUN_TEST(test_a_length_that_is_wrong);
        RUN_TEST(test_a_wire);
        RUN_TEST(test_a_wire_from_the_middle);
        RUN_TEST(test_a_wire_with_a_hole);
        RUN_TEST(test_a_loop_that_comes_too_late);
        RUN_TEST(test_an_answer_with_a_hole);
        RUN_TEST(test_a_handler_that_is_too_slow);
        RUN_TEST(test_without_the_interrupt);
        RUN_TEST(test_a_loop_that_sleeps);
        RUN_TEST(test_two_interrupts_at_once);
        RUN_TEST(test_an_overrun);
        RUN_TEST(test_quiet_while_it_sends);
        RUN_TEST(test_a_reception_that_stopped);
        RUN_TEST(test_noise);
        RUN_TEST(test_the_end_of_the_memory_at_any_time);
        RUN_TEST(test_calls_from_a_handler);
        RUN_TEST(test_a_device_that_answers);
        RUN_TEST(test_a_text_is_out);
        RUN_TEST(test_a_job_step_by_step);
        RUN_TEST(test_another_thread_writes);
        RUN_TEST(test_another_thread);
        RUN_TEST(test_another_thread_reads);
        RUN_TEST(test_a_wait_for_the_mutex);
        RUN_TEST(test_a_mutex_that_fails);
        RUN_TEST(test_stop_and_start);
        RUN_TEST(test_all_that_was_on_the_wire_is_traced);
        RUN_TEST(test_anything);
    }

    return UNITY_END();
}

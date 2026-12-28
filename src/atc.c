/**
 * @file        atc.c
 * @brief       AT commands on a UART, for modems, WiFi and Bluetooth modules, on the STM32 HAL.
 *
 * @author      Nima Askari (NimaLTD)
 * @website     https://nimaltd.com
 * @email       nima.askari@gmail.com
 * @github      https://www.github.com/nimaltd
 * @linkedin    https://www.linkedin.com/in/nimaltd
 * @youtube     https://www.youtube.com/@nimaltd
 * @instagram   https://instagram.com/github.nimaltd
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

#include "atc.h"

#include <ctype.h>
#include <string.h>

/*
 * ****************************************************************************************************
 * Macros
 * ****************************************************************************************************
*/

/* What ends a command. Some modules want both, and none minds the second one. */
#define ATC_LINE_END            "\r\n"
#define ATC_LINE_END_LEN        2U

/* What every command starts with. Its name comes after it. */
#define ATC_PREFIX              "AT"
#define ATC_PREFIX_LEN          2U

/* The place of a length in a pattern, and the length of a line without one. */
#define ATC_LEN                 "<len>"
#define ATC_LEN_LEN             5U
#define ATC_NO_LEN              0xFFFFFFFFU

/* So many raw bytes come in atc_raw(). It is never counted down. */
#define ATC_ENDLESS             0xFFFFFFFFU

/* The lines that end a command as failed, whatever it expects. The last is ESP-AT's:
   it still does the command before, and has dropped this one. */
#define ATC_FAILED              "ERROR|ERROR:|+CME ERROR:|+CMS ERROR:|busy "

/* The prompts that are a line. The others are one of two characters without an end. */
#define ATC_PROMPTS             "CONNECT|DOWNLOAD"

/* The bits of a character on the wire with its start, parity and stop. */
#define ATC_CHAR_BITS           11U

/* How long a waiting call waits for the reader when another thread has it. A handler
   that makes the call has it itself, and would wait for ever. */
#define ATC_PATIENCE_MS         100U

/* What bytes on their way out get beyond their time on the wire, for a flow control. */
#define ATC_WRITE_MS            1000U

/* A place for the tests to play another thread that gets in right when a command has ended.
   Nothing is generated unless the tests define it. */
#ifndef ATC_TEST_HOOK
#define ATC_TEST_HOOK()         do { } while (0)
#endif

/*
 * ****************************************************************************************************
 * Types
 * ****************************************************************************************************
*/

/*****************************************************************************************************/
/**
 * @brief What is being done. From ATC_STEP_COMMAND on it is a command, from ATC_STEP_PROMPT on it is
 *        all out, and what comes in may be its answer.
 */
typedef enum
{
    ATC_STEP_IDLE    = 0, /**< Nothing.                                  */
    ATC_STEP_WRITE   = 1, /**< atc_write() has the transmitter.          */
    ATC_STEP_COMMAND = 2, /**< The command is on its way out.            */
    ATC_STEP_END     = 3, /**< The end of its line is.                   */
    ATC_STEP_PROMPT  = 4, /**< The module is to ask for the data.        */
    ATC_STEP_DATA    = 5, /**< The data is on its way out.               */
    ATC_STEP_ANSWER  = 6, /**< The module is to say what is expected.    */

} atc_step_t;

/*
 * ****************************************************************************************************
 * Private function prototypes
 * ****************************************************************************************************
*/

static atc_err_t  atc_run(atc_t *handle, const atc_job_t *job);
static atc_err_t  atc_run_nb(atc_t *handle, const atc_job_t *job);
static atc_err_t  atc_begin(atc_t *handle, const atc_job_t *job, bool waited);
static atc_err_t  atc_advance(atc_t *handle, bool waited);
static void       atc_end(atc_t *handle, atc_err_t result);
static bool       atc_claim(atc_t *handle);
static bool       atc_claim_wait(atc_t *handle);
static bool       atc_reserve(atc_t *handle, atc_step_t step);
static void       atc_reset(atc_t *handle);
static void       atc_listen(atc_t *handle, uint16_t from);
static bool       atc_full(const atc_t *handle, uint16_t size);
static uint32_t   atc_look(atc_t *handle);
static void       atc_drop(atc_t *handle);
static void       atc_consume(atc_t *handle, uint32_t count);
static void       atc_trace(atc_t *handle);
static bool       atc_transmit(atc_t *handle, const void *data, size_t len);
static uint32_t   atc_time(const atc_t *handle, size_t len);
static void       atc_pass(atc_t *handle);
static void       atc_sent(atc_t *handle);
static bool       atc_late(const atc_t *handle);
static bool       atc_sending(const atc_t *handle);
static uint32_t   atc_text(atc_t *handle, uint32_t count);
static bool       atc_char(atc_t *handle, char c);
static uint32_t   atc_bytes(atc_t *handle, uint32_t count);
static bool       atc_header(atc_t *handle, bool ended);
static void       atc_prompted(atc_t *handle);
static void       atc_line(atc_t *handle);
static bool       atc_echo(const atc_t *handle);
static bool       atc_answer(atc_t *handle);
static bool       atc_expected(atc_t *handle);
static void       atc_keep(atc_t *handle);
static void       atc_put(atc_t *handle, char c);
static bool       atc_event(atc_t *handle);
static size_t     atc_own(const atc_t *handle);
static void       atc_hand(atc_t *handle, atc_handler_t handler, const uint8_t *data, uint16_t len);
static const char *atc_find(const char *patterns, const char *line);
static bool       atc_match(const char *pattern, const char *line, bool ended, uint32_t *len);

/*
 * ****************************************************************************************************
 * Public function implementations
 * ****************************************************************************************************
*/

/*****************************************************************************************************/
/**
 * @brief Set up a UART for AT commands, and start to receive into memory.
 *
 * @param[out] handle  Handle to set up.
 * @param[in]  huart   A UART for this alone, set up by CubeMX, with its global interrupt on. A DMA on
 *                     its receive or its transmit is used. The one that sends is in Normal mode.
 * @param[out] memory  Room for what comes in, where the DMA can write. It must stay, as a global does.
 * @param[in]  size    Its size in bytes, ATC_SIZE_MIN at least.
 * @return ATC_ERR_NONE, ATC_ERR_INVALID for a UART or a size that does not fit, or ATC_ERR_MUTEX.
 */
atc_err_t atc_init(atc_t *handle, UART_HandleTypeDef *huart, uint8_t *memory, uint16_t size)
{
    atc_err_t err = ATC_ERR_INVALID;

    assert_param(handle != NULL);
    assert_param(huart != NULL);
    assert_param(memory != NULL);

    /* Not ready until the end, and every call refuses a handle that is not. */
    handle->priv.huart   = NULL;
    handle->priv.ready   = false;
    handle->priv.claimed = false;

    /* Runs once. A check that fails breaks out to the one return at the end. */
    do
    {
        /* No baud rate: CubeMX's init comes later. A transmit DMA that goes round and
           round would send a command over and over. */
        if ((size < ATC_SIZE_MIN) || (huart->Init.BaudRate == 0U) ||
            ((huart->hdmatx != NULL) && (huart->hdmatx->Init.Mode != DMA_NORMAL)))
        {
            break;
        }

        if (osal_mutex_create(&handle->priv.mutex) != OSAL_ERR_NONE)
        {
            err = ATC_ERR_MUTEX;
            break;
        }

        /* Whatever ran on the UART is over. */
        (void)HAL_UART_Abort(huart);

        /* One by one, as the mutex has to stay as it is. */
        handle->data.lost        = 0U;
        handle->priv.event_count = 0U;
        handle->priv.ring        = memory;
        handle->priv.ring_size   = size / 2U;
        handle->priv.line        = (char *)&memory[size / 2U];
        handle->priv.line_size   = size - (size / 2U);
        handle->priv.step        = (uint8_t)ATC_STEP_IDLE;
        handle->priv.waited      = false;
        handle->priv.result      = ATC_ERR_NONE;
        handle->priv.left        = 0U;
        handle->priv.huart       = huart;

        atc_reset(handle);
        err = ATC_ERR_NONE;
    }
    while (false);

    return err;
}

/*****************************************************************************************************/
/**
 * @brief Stop to receive, before Stop mode, or before the UART gets another baud rate.
 *
 * @param[in,out] handle  Handle from atc_init().
 * @return ATC_ERR_NONE, ATC_ERR_INVALID without an init or when it is stopped already, or ATC_ERR_BUSY
 *         while a command runs.
 */
atc_err_t atc_stop(atc_t *handle)
{
    atc_err_t err = ATC_ERR_BUSY;

    assert_param(handle != NULL);

    if (atc_claim(handle))
    {
        if (!handle->priv.ready)
        {
            err = ATC_ERR_INVALID;
        }
        else if (atc_reserve(handle, ATC_STEP_WRITE))
        {
            handle->priv.ready = false;
            (void)HAL_UART_Abort(handle->priv.huart);
            handle->priv.step = (uint8_t)ATC_STEP_IDLE;
            err               = ATC_ERR_NONE;
        }
        else
        {
            /* A command runs, or a text goes out. */
        }

        handle->priv.claimed = false;
    }

    return err;
}

/*****************************************************************************************************/
/**
 * @brief Receive again after atc_stop(). The table of events is still there, and so is atc_raw().
 *
 * @param[in,out] handle  Handle from atc_init().
 * @return ATC_ERR_NONE, or ATC_ERR_INVALID without an init or when it was not stopped.
 */
atc_err_t atc_start(atc_t *handle)
{
    atc_err_t err = ATC_ERR_INVALID;

    assert_param(handle != NULL);

    if ((handle->priv.huart != NULL) && !handle->priv.ready)
    {
        atc_reset(handle);
        err = ATC_ERR_NONE;
    }

    return err;
}

/*****************************************************************************************************/
/**
 * @brief Say who gets the lines the module sends by itself. The first row that fits gets a line.
 *
 * @param[in,out] handle  Handle from atc_init().
 * @param[in]     events  The table, with { NULL, NULL } as its last row. It must stay, as a const
 *                        global does. NULL for none.
 */
void atc_set_events(atc_t *handle, const atc_event_t *events)
{
    uint16_t count = 0U;

    assert_param(handle != NULL);

    /* Counted once, here. A table without its last row fails at this call, and not at some line
       that comes an hour later. */
    while ((events != NULL) && (events[count].pattern != NULL))
    {
        assert_param(events[count].handler != NULL);
        count++;
    }

    handle->priv.events      = events;
    handle->priv.event_count = count;
}

/*****************************************************************************************************/
/**
 * @brief Keep the receiver going. Call it from HAL_UARTEx_RxEventCallback().
 *
 * @param[in,out] handle  Handle from atc_init().
 * @param[in]     size    What the callback was given.
 */
void atc_irq(atc_t *handle, uint16_t size)
{
    uint16_t next = 0U;

    assert_param(handle != NULL);

    if (handle->priv.ready)
    {
        if (atc_full(handle, size))
        {
            /* Counted, so a reader that comes too late finds out. */
            handle->priv.laps++;
        }
        else
        {
            next = handle->priv.begin + size;
        }

        /* A circular DMA goes on by itself. Anything else has stopped, at the end or because
           the line went quiet, and goes on from there. */
        if (handle->priv.huart->RxState != HAL_UART_STATE_BUSY_RX)
        {
            atc_listen(handle, next);
        }
    }
}

/*****************************************************************************************************/
/**
 * @brief Send a command, and wait for what is expected. Not from an interrupt, nor from a handler.
 *
 * @param[in,out] handle      Handle from atc_init().
 * @param[in]     command     The command without its line end, such as "AT+CSQ". NULL to only wait.
 * @param[in]     expect      The line that ends it, such as "OK" or "+CIPOPEN:", written as a pattern of
 *                            atc_event_t. After a '|', others that end it as ATC_ERR_ERROR.
 * @param[out]    answer      The lines of the answer, a '\n' between two, without the OK. NULL for none.
 * @param[in]     size        The room in answer.
 * @param[in]     timeout_ms  What the module may take, from its manual. HAL_MAX_DELAY waits for ever.
 * @return ATC_ERR_NONE, or the ATC_ERR_ value that says what went wrong.
 */
atc_err_t atc_command(atc_t *handle, const char *command, const char *expect, char *answer,
                      size_t size, uint32_t timeout_ms)
{
    const atc_job_t job = {command, NULL, 0U, expect, answer, size, timeout_ms};

    assert_param(handle != NULL);
    assert_param(expect != NULL);

    return atc_run(handle, &job);
}

/*****************************************************************************************************/
/**
 * @brief Send a command, bytes once the module asks for them, and wait for what is expected. Not from an
 *        interrupt, nor from a handler.
 *
 * @param[in,out] handle      Handle from atc_init().
 * @param[in]     command     The command without its line end, such as "AT+CIPSEND=0,5".
 * @param[in]     data        The bytes. They go out after a '>', a '@', CONNECT or DOWNLOAD.
 * @param[in]     len         How many, 1 at least.
 * @param[in]     expect      The line that ends it, as for atc_command(). One before the data is none.
 * @param[out]    answer      The lines of the answer, a '\n' between two, without the OK. NULL for none.
 * @param[in]     size        The room in answer.
 * @param[in]     timeout_ms  What the module may take for all of it. HAL_MAX_DELAY waits for ever.
 * @return ATC_ERR_NONE, or the ATC_ERR_ value that says what went wrong.
 */
atc_err_t atc_command_data(atc_t *handle, const char *command, const void *data, uint16_t len,
                           const char *expect, char *answer, size_t size, uint32_t timeout_ms)
{
    const atc_job_t job = {command, data, len, expect, answer, size, timeout_ms};

    assert_param(handle != NULL);
    assert_param(command != NULL);
    assert_param(data != NULL);
    assert_param(expect != NULL);

    return atc_run(handle, &job);
}

/*****************************************************************************************************/
/**
 * @brief atc_command() as a job. Returns at once, and atc_process() moves it on. Not from an interrupt.
 *
 * command, expect and answer must stay where they are until atc_process() returns something other than
 * ATC_ERR_BUSY.
 *
 * @param[in,out] handle      Handle from atc_init().
 * @param[in]     command     The command without its line end. NULL to only wait.
 * @param[in]     expect      The line that ends it, as for atc_command().
 * @param[out]    answer      The lines of the answer. NULL for none.
 * @param[in]     size        The room in answer.
 * @param[in]     timeout_ms  What the module may take. HAL_MAX_DELAY waits for ever.
 * @return ATC_ERR_NONE once started, ATC_ERR_BUSY when another command runs, or what went wrong.
 */
atc_err_t atc_command_nb(atc_t *handle, const char *command, const char *expect, char *answer,
                         size_t size, uint32_t timeout_ms)
{
    const atc_job_t job = {command, NULL, 0U, expect, answer, size, timeout_ms};

    assert_param(handle != NULL);
    assert_param(expect != NULL);

    return atc_run_nb(handle, &job);
}

/*****************************************************************************************************/
/**
 * @brief atc_command_data() as a job. Returns at once, and atc_process() moves it on. Not from an
 *        interrupt.
 *
 * command, data, expect and answer must stay where they are until atc_process() returns something other
 * than ATC_ERR_BUSY.
 *
 * @param[in,out] handle      Handle from atc_init().
 * @param[in]     command     The command without its line end.
 * @param[in]     data        The bytes, for when the module asks for them.
 * @param[in]     len         How many, 1 at least.
 * @param[in]     expect      The line that ends it, as for atc_command_data().
 * @param[out]    answer      The lines of the answer. NULL for none.
 * @param[in]     size        The room in answer.
 * @param[in]     timeout_ms  What the module may take for all of it. HAL_MAX_DELAY waits for ever.
 * @return ATC_ERR_NONE once started, ATC_ERR_BUSY when another command runs, or what went wrong.
 */
atc_err_t atc_command_data_nb(atc_t *handle, const char *command, const void *data, uint16_t len,
                              const char *expect, char *answer, size_t size, uint32_t timeout_ms)
{
    const atc_job_t job = {command, data, len, expect, answer, size, timeout_ms};

    assert_param(handle != NULL);
    assert_param(command != NULL);
    assert_param(data != NULL);
    assert_param(expect != NULL);

    return atc_run_nb(handle, &job);
}

/*****************************************************************************************************/
/**
 * @brief Read what came in, call the handlers, move the job on, and say how it goes. Call it on every
 *        pass of the loop, also without a job. Not from an interrupt.
 *
 * @param[in,out] handle  Handle from atc_init().
 * @return ATC_ERR_BUSY while a command runs, then how it ended: ATC_ERR_NONE when it worked. Asked
 *         again, it says the same until the next one. ATC_ERR_INVALID without an init.
 */
atc_err_t atc_process(atc_t *handle)
{
    assert_param(handle != NULL);

    return atc_advance(handle, false);
}

/*****************************************************************************************************/
/**
 * @brief Send text as it is, and wait for nothing but its end. For an answer of your own, also from a
 *        handler. Not from an interrupt.
 *
 * @param[in,out] handle  Handle from atc_init().
 * @param[in]     text    The text with its line ends, such as "\r\nOK\r\n".
 * @return ATC_ERR_NONE, ATC_ERR_INVALID, ATC_ERR_BUSY while a command runs, or ATC_ERR_UART.
 */
atc_err_t atc_write(atc_t *handle, const char *text)
{
    size_t len;

    assert_param(text != NULL);

    len = strlen(text);

    /* Too long becomes nothing, and that is refused. */
    return atc_write_data(handle, text, (len <= UINT16_MAX) ? (uint16_t)len : 0U);
}

/*****************************************************************************************************/
/**
 * @brief Send bytes as they are, and wait for nothing but their end. Also from a handler. Not from an
 *        interrupt.
 *
 * @param[in,out] handle  Handle from atc_init().
 * @param[in]     data    The bytes.
 * @param[in]     len     How many, 1 at least.
 * @return ATC_ERR_NONE, ATC_ERR_INVALID, ATC_ERR_BUSY while a command runs, or ATC_ERR_UART.
 */
atc_err_t atc_write_data(atc_t *handle, const void *data, uint16_t len)
{
    atc_err_t err = ATC_ERR_INVALID;
    uint32_t  start;

    assert_param(handle != NULL);
    assert_param(data != NULL);

    /* Runs once. A check that fails breaks out to the one return at the end. */
    do
    {
        if (!handle->priv.ready || (len == 0U))
        {
            break;
        }

        if (!atc_reserve(handle, ATC_STEP_WRITE))
        {
            err = ATC_ERR_BUSY;
            break;
        }

        /* No break from here on: the transmitter is taken, and is given back below. */
        start = HAL_GetTick();
        err   = atc_transmit(handle, data, len) ? ATC_ERR_NONE : ATC_ERR_UART;

        /* The bytes are the caller's, and have to stay until the last one is out. */
        while ((err == ATC_ERR_NONE) && (handle->priv.huart->gState != HAL_UART_STATE_READY))
        {
            osal_pause();

            if ((HAL_GetTick() - start) > (atc_time(handle, len) + ATC_WRITE_MS))
            {
                (void)HAL_UART_AbortTransmit(handle->priv.huart);
                err = ATC_ERR_UART;
            }
        }

        handle->priv.step = (uint8_t)ATC_STEP_IDLE;
    }
    while (false);

    return err;
}

/*****************************************************************************************************/
/**
 * @brief Give every byte that comes to one handler as it is, for a module that is no more than a wire.
 *        Commands are refused meanwhile. Not from an interrupt, nor from a handler.
 *
 * @param[in,out] handle   Handle from atc_init().
 * @param[in]     handler  Who gets them. NULL to read lines again.
 * @return ATC_ERR_NONE, ATC_ERR_INVALID without an init, or ATC_ERR_BUSY while a command runs.
 */
atc_err_t atc_raw(atc_t *handle, atc_handler_t handler)
{
    atc_err_t err = ATC_ERR_BUSY;

    assert_param(handle != NULL);

    if (atc_claim_wait(handle))
    {
        if (!handle->priv.ready)
        {
            err = ATC_ERR_INVALID;
        }
        else if (handle->priv.step < (uint8_t)ATC_STEP_COMMAND)
        {
            /* What has come and nobody has read is the handler's too: the first bytes may be
               right behind the CONNECT. */
            handle->priv.line[0]  = '\0';
            handle->priv.line_len = 0U;
            handle->priv.offset   = 0U;
            handle->priv.reader   = handler;
            handle->priv.left     = (handler != NULL) ? ATC_ENDLESS : 0U;
            err                   = ATC_ERR_NONE;
        }
        else
        {
            /* A command runs. */
        }

        handle->priv.claimed = false;
    }

    return err;
}

/*****************************************************************************************************/
/**
 * @brief See every byte that goes out and comes in. Does nothing until you write your own.
 *
 * Comes from the thread that sends or reads, never from an interrupt. Of this library it may call
 * nothing.
 *
 * @param[in] handle  The module.
 * @param[in] sent    true for what goes out, false for what came in.
 * @param[in] data    The bytes. No '\0' at the end.
 * @param[in] len     How many.
 */
__weak void atc_trace_cb(atc_t *handle, bool sent, const uint8_t *data, uint16_t len)
{
    (void)handle;
    (void)sent;
    (void)data;
    (void)len;
}

/*
 * ****************************************************************************************************
 * Private function implementations
 * ****************************************************************************************************
*/

/*****************************************************************************************************/
/**
 * @brief Do a job and wait for its end. Other threads run meanwhile.
 *
 * @param[in,out] handle  Handle from atc_init().
 * @param[in]     job     The job.
 * @return How it ended, or why it did not start.
 */
static atc_err_t atc_run(atc_t *handle, const atc_job_t *job)
{
    atc_err_t err = ATC_ERR_INVALID;

    /* Runs once. A check that fails breaks out to the one return at the end. */
    do
    {
        if (!handle->priv.ready)
        {
            break;
        }

        /* Taken and given back at once. A handler that calls this has the reader itself, and
           may have the mutex too. It would wait for that for ever, so it ends here. */
        if (!atc_claim_wait(handle))
        {
            err = ATC_ERR_BUSY;
            break;
        }

        handle->priv.claimed = false;

        /* For ever is safe: whoever has the module gives it back when its own command has
           ended, and that has a time. */
        if (osal_mutex_lock(&handle->priv.mutex, HAL_MAX_DELAY) != OSAL_ERR_NONE)
        {
            err = ATC_ERR_MUTEX;
            break;
        }

        /* No break from here on: the mutex is held, and is given back below. */
        err = ATC_ERR_BUSY;

        if (atc_claim_wait(handle))
        {
            err                  = atc_begin(handle, job, true);
            handle->priv.claimed = false;
        }

        /* One refused started nothing, so there is nothing to wait for. */
        if (err == ATC_ERR_NONE)
        {
            do
            {
                osal_pause();
                err = atc_advance(handle, true);
            }
            while (err == ATC_ERR_BUSY);
        }

        osal_mutex_unlock(&handle->priv.mutex);
    }
    while (false);

    return err;
}

/*****************************************************************************************************/
/**
 * @brief Start a job for atc_process() to move on.
 *
 * @param[in,out] handle  Handle from atc_init(), or one without.
 * @param[in]     job     The job.
 * @return ATC_ERR_NONE once started, or why not.
 */
static atc_err_t atc_run_nb(atc_t *handle, const atc_job_t *job)
{
    atc_err_t err = ATC_ERR_BUSY;

    /* Refused when another thread reads what came in, and in a handler. */
    if (atc_claim(handle))
    {
        err                  = atc_begin(handle, job, false);
        handle->priv.claimed = false;
    }

    return err;
}

/*****************************************************************************************************/
/**
 * @brief Check a job, and send its command.
 *
 * @param[in,out] handle  Handle that the caller has claimed.
 * @param[in]     job     The job.
 * @param[in]     waited  true when a call waits for it.
 * @return ATC_ERR_NONE once started, or why not.
 */
static atc_err_t atc_begin(atc_t *handle, const atc_job_t *job, bool waited)
{
    atc_err_t err = ATC_ERR_BUSY;
    size_t    len = (job->command != NULL) ? strlen(job->command) : 0U;

    if (!handle->priv.ready)
    {
        err = ATC_ERR_INVALID;
    }
    else if (handle->priv.left == ATC_ENDLESS)
    {
        /* The answer would go to the handler of atc_raw(). */
    }
    else if (atc_reserve(handle, ATC_STEP_COMMAND))
    {
        /* What was lost until now was before this command, and is no fault of its answer. */
        (void)atc_look(handle);

        handle->priv.job        = *job;
        handle->priv.job.size   = (job->answer != NULL) ? job->size : 0U;
        handle->priv.waited     = waited;
        handle->priv.ok         = (job->command == NULL);
        handle->priv.found      = false;
        handle->priv.cut        = false;
        handle->priv.lost       = false;
        handle->priv.answer_len = 0U;
        handle->priv.start      = HAL_GetTick();
        handle->priv.wire       = atc_time(handle, len + ATC_LINE_END_LEN + job->len);

        if (handle->priv.job.size > 0U)
        {
            job->answer[0] = '\0';
        }

        if ((job->data != NULL) && (job->len == 0U))
        {
            atc_end(handle, ATC_ERR_INVALID);
        }
        else if (job->command == NULL)
        {
            /* Only to wait. No OK comes without a command, so none is waited for. */
            handle->priv.step = (uint8_t)ATC_STEP_ANSWER;
        }
        else if ((len == 0U) || (len > UINT16_MAX))
        {
            atc_end(handle, ATC_ERR_INVALID);
        }
        else if (!atc_transmit(handle, job->command, len))
        {
            atc_end(handle, ATC_ERR_UART);
        }
        else
        {
            /* It is on its way out. */
        }

        /* Not a look for idle: after atc_end(), atc_write() in another thread may have begun. */
        err = (handle->priv.step < (uint8_t)ATC_STEP_COMMAND) ? handle->priv.result : ATC_ERR_NONE;
    }
    else
    {
        /* Another command runs, or a text goes out. */
    }

    return err;
}

/*****************************************************************************************************/
/**
 * @brief Read what came in and move the job on, if nobody else does, and it is one of the caller's kind.
 *
 * @param[in,out] handle  Handle from atc_init(), or one without.
 * @param[in]     waited  true from a call that waits for its own job.
 * @return ATC_ERR_BUSY while a job runs, then how it ended.
 */
static atc_err_t atc_advance(atc_t *handle, bool waited)
{
    atc_err_t err = ATC_ERR_BUSY;

    if (atc_claim(handle))
    {
        if (!handle->priv.ready)
        {
            err = ATC_ERR_INVALID;
        }
        else if (handle->priv.waited == waited)
        {
            atc_pass(handle);

            if (handle->priv.step < (uint8_t)ATC_STEP_COMMAND)
            {
                err = handle->priv.result;
            }
        }
        else
        {
            /* Another thread waits for this one in atc_command(), and moves it on itself. */
        }

        handle->priv.claimed = false;
    }

    return err;
}

/*****************************************************************************************************/
/**
 * @brief End the job.
 *
 * @param[in,out] handle  Handle with a job, claimed by the caller.
 * @param[in]     result  How it ended.
 */
static void atc_end(atc_t *handle, atc_err_t result)
{
    atc_err_t err = result;

    /* Refused half way: what is still to go out would be a command to the module. */
    if (atc_sending(handle))
    {
        (void)HAL_UART_AbortTransmit(handle->priv.huart);
    }

    /* With a hole in what came in, the answer may have one, and a line that never came
       may have come. */
    if (handle->priv.lost && ((err == ATC_ERR_NONE) || (err == ATC_ERR_TIMEOUT)))
    {
        err = ATC_ERR_LOST;
    }
    else if (handle->priv.cut && (err == ATC_ERR_NONE))
    {
        err = ATC_ERR_SIZE;
    }
    else
    {
        /* As it is. */
    }

    /* The step last: with it, atc_write() in another thread may begin. */
    handle->priv.result = err;
    handle->priv.waited = false;
    handle->priv.step   = (uint8_t)ATC_STEP_IDLE;

    ATC_TEST_HOOK();
}

/*****************************************************************************************************/
/**
 * @brief Take the reader, unless somebody has it. Give it back with claimed = false.
 *
 * @param[in,out] handle  The handle.
 * @return true when it is the caller's.
 */
static bool atc_claim(atc_t *handle)
{
    bool     claimed;
    uint32_t primask = __get_PRIMASK();

    /* Two threads may ask at once, and only one may get it. */
    __disable_irq();
    claimed              = !handle->priv.claimed;
    handle->priv.claimed = true;
    __set_PRIMASK(primask);

    return claimed;
}

/*****************************************************************************************************/
/**
 * @brief Take the reader, and wait a little for another thread to give it back.
 *
 * @param[in,out] handle  Handle from atc_init().
 * @return true when it is the caller's.
 */
static bool atc_claim_wait(atc_t *handle)
{
    uint32_t start   = HAL_GetTick();
    bool     claimed = atc_claim(handle);

    while (!claimed && ((HAL_GetTick() - start) <= ATC_PATIENCE_MS))
    {
        osal_pause();
        claimed = atc_claim(handle);
    }

    return claimed;
}

/*****************************************************************************************************/
/**
 * @brief Take the transmitter for a command or a text, unless one has it.
 *
 * @param[in,out] handle  Handle from atc_init().
 * @param[in]     step    What it is taken for.
 * @return true when it is the caller's.
 */
static bool atc_reserve(atc_t *handle, atc_step_t step)
{
    bool     reserved = false;
    uint32_t primask  = __get_PRIMASK();

    __disable_irq();

    if (handle->priv.step == (uint8_t)ATC_STEP_IDLE)
    {
        handle->priv.step = (uint8_t)step;
        reserved          = true;
    }

    __set_PRIMASK(primask);

    return reserved;
}

/*****************************************************************************************************/
/**
 * @brief Forget all that came in, and receive.
 *
 * @param[in,out] handle  Handle with its UART and its memory, not ready.
 */
static void atc_reset(atc_t *handle)
{
    handle->priv.head      = 0U;
    handle->priv.tail      = 0U;
    handle->priv.laps      = 0U;
    handle->priv.laps_seen = 0U;
    atc_drop(handle);

    /* Before the first byte: the interrupt looks at it. */
    handle->priv.ready = true;
    atc_listen(handle, 0U);
}

/*****************************************************************************************************/
/**
 * @brief Receive into the ring, by DMA when the UART has one for it. Also from the interrupt.
 *
 * @param[in,out] handle  Handle with its UART free to receive.
 * @param[in]     from    Where in the ring to begin.
 */
static void atc_listen(atc_t *handle, uint16_t from)
{
    UART_HandleTypeDef *huart = handle->priv.huart;
    uint8_t            *ring  = &handle->priv.ring[from];
    uint16_t           half   = handle->priv.ring_size / 2U;
    uint16_t           room;
    uint32_t           primask;

    /* A DMA tells when it is half way, and wakes a program that sleeps. Without one nothing
       does, so there it is two receptions, each of half the ring. */
    handle->priv.begin = from;
    handle->priv.end   = ((huart->hdmarx == NULL) && (from < half)) ? half : handle->priv.ring_size;
    room               = handle->priv.end - from;

    /* Refused, the reception stays stopped, and atc_look() tries again. */
    if (huart->hdmarx != NULL)
    {
        (void)HAL_UARTEx_ReceiveToIdle_DMA(huart, ring, room);
    }
    else
    {
        (void)HAL_UARTEx_ReceiveToIdle_IT(huart, ring, room);
    }

    /* With these on, the HAL ends a reception by DMA at the first byte with some noise on it.
       A module that powers up makes noise, and has to be heard after it. The transmitter's
       interrupt changes the same registers, so it has to wait. */
    primask = __get_PRIMASK();
    __disable_irq();
    __HAL_UART_DISABLE_IT(huart, UART_IT_PE);
    __HAL_UART_DISABLE_IT(huart, UART_IT_ERR);
    __set_PRIMASK(primask);
}

/*****************************************************************************************************/
/**
 * @brief See whether an event of the HAL is the one at the end of the ring.
 *
 * @param[in] handle  Handle from atc_init().
 * @param[in] size    What the callback was given.
 * @return true when it is, false half way or on a line that went quiet.
 */
static bool atc_full(const atc_t *handle, uint16_t size)
{
    bool full = (size == (handle->priv.ring_size - handle->priv.begin));

#ifdef HAL_UART_RXEVENT_TC
    /* With a DMA this HAL needs more than the size. A line that goes quiet right at the end
       gives the full one a second time, and a DMA that has gone on by now makes it a small
       one. An older HAL does neither. */
    if (handle->priv.huart->hdmarx != NULL)
    {
        full = (handle->priv.huart->RxEventType == HAL_UART_RXEVENT_TC);
    }
#endif

    return full;
}

/*****************************************************************************************************/
/**
 * @brief See how far the reception has come, and whether it has written over bytes nobody has read.
 *
 * @param[in,out] handle  Handle that the caller has claimed.
 * @return The bytes to read. 0 after a loss, and what was there is dropped.
 */
static uint32_t atc_look(atc_t *handle)
{
    const UART_HandleTypeDef *huart = handle->priv.huart;
    uint32_t                 laps;
    uint16_t                 left;
    uint16_t                 head;
    bool                     stopped;
    uint32_t                 primask = __get_PRIMASK();

    /* All of one moment: atc_irq() begins the next reception, and changes every one of them. */
    __disable_irq();

    /* The laps first. If the DMA starts over in between, that is a lap this knows of and the
       count does not yet, which is no loss. The other way round it would look like one. */
    laps    = handle->priv.laps;
    stopped = (huart->RxState != HAL_UART_STATE_BUSY_RX);
    left    = (huart->hdmarx != NULL) ? (uint16_t)__HAL_DMA_GET_COUNTER(huart->hdmarx)
                                      : huart->RxXferCount;
    head    = handle->priv.end - left;
    __set_PRIMASK(primask);

    if (head < handle->priv.head)
    {
        handle->priv.laps_seen++;
        handle->priv.unread += handle->priv.ring_size;
    }

    handle->priv.unread += head;
    handle->priv.unread -= handle->priv.head;
    handle->priv.head    = head;

    if (stopped || ((int32_t)(laps - handle->priv.laps_seen) > 0) ||
        (handle->priv.unread > handle->priv.ring_size))
    {
        handle->data.lost++;
        handle->priv.lost = true;

        /* The hole may be anywhere, so nothing half read is worth keeping. */
        handle->priv.laps_seen = laps;
        handle->priv.tail      = (head < handle->priv.ring_size) ? head : 0U;
        atc_drop(handle);

        if (stopped)
        {
            handle->priv.head = 0U;
            handle->priv.tail = 0U;
            atc_listen(handle, 0U);
        }
    }

    return handle->priv.unread;
}

/*****************************************************************************************************/
/**
 * @brief Forget what was not read, and what was half read.
 *
 * @param[in,out] handle  Handle that the caller has claimed, or that is not ready.
 */
static void atc_drop(atc_t *handle)
{
    handle->priv.unread   = 0U;
    handle->priv.traced   = 0U;
    handle->priv.line_len = 0U;

    /* A count of raw bytes is wrong now. atc_raw() has none, and goes on. */
    if (handle->priv.left != ATC_ENDLESS)
    {
        handle->priv.left = 0U;
    }
}

/*****************************************************************************************************/
/**
 * @brief Mark bytes as read.
 *
 * @param[in,out] handle  Handle that the caller has claimed.
 * @param[in]     count   How many, not past the end of the ring.
 */
static void atc_consume(atc_t *handle, uint32_t count)
{
    handle->priv.unread -= count;
    handle->priv.traced -= count;
    handle->priv.tail   += (uint16_t)count;

    if (handle->priv.tail == handle->priv.ring_size)
    {
        handle->priv.tail = 0U;
    }
}

/*****************************************************************************************************/
/**
 * @brief Show what has come in since the last time.
 *
 * @param[in,out] handle  Handle that the caller has claimed.
 */
static void atc_trace(atc_t *handle)
{
    uint32_t size  = handle->priv.ring_size;
    uint32_t count = handle->priv.unread - handle->priv.traced;
    uint32_t from  = (handle->priv.tail + handle->priv.traced) % size;
    uint32_t first = size - from;

    /* Around the end of the ring it is two pieces. */
    first = (count < first) ? count : first;

    if (first > 0U)
    {
        atc_trace_cb(handle, false, &handle->priv.ring[from], (uint16_t)first);
    }

    if (count > first)
    {
        atc_trace_cb(handle, false, handle->priv.ring, (uint16_t)(count - first));
    }

    handle->priv.traced = handle->priv.unread;
}

/*****************************************************************************************************/
/**
 * @brief Start to send bytes, by DMA when the UART has one for it.
 *
 * @param[in,out] handle  Handle with its transmitter taken.
 * @param[in]     data    The bytes. They stay until they are out.
 * @param[in]     len     How many, up to 65535.
 * @return true once they are on their way.
 */
static bool atc_transmit(atc_t *handle, const void *data, size_t len)
{
    UART_HandleTypeDef *huart = handle->priv.huart;
    HAL_StatusTypeDef  status;
    uint32_t           primask;

    atc_trace_cb(handle, true, data, (uint16_t)len);

    /* Older versions of the HAL lock the handle while they begin to send, and refuse to
       receive meanwhile. atc_irq() may not come in between. */
    primask = __get_PRIMASK();
    __disable_irq();

    /* Older versions of the HAL take no const, but only read them all the same. */
    if (huart->hdmatx != NULL)
    {
        status = HAL_UART_Transmit_DMA(huart, (uint8_t *)data, (uint16_t)len);
    }
    else
    {
        status = HAL_UART_Transmit_IT(huart, (uint8_t *)data, (uint16_t)len);
    }

    __set_PRIMASK(primask);

    return (status == HAL_OK);
}

/*****************************************************************************************************/
/**
 * @brief How long bytes take on the wire.
 *
 * @param[in] handle  Handle with its UART.
 * @param[in] len     How many.
 * @return Milliseconds, rounded up.
 */
static uint32_t atc_time(const atc_t *handle, size_t len)
{
    return (((uint32_t)len * ATC_CHAR_BITS * 1000U) / handle->priv.huart->Init.BaudRate) + 1U;
}

/*****************************************************************************************************/
/**
 * @brief Read all that has come in, and move the job on.
 *
 * @param[in,out] handle  Handle that the caller has claimed.
 */
static void atc_pass(atc_t *handle)
{
    /* In this order: every byte seen here came before the look at the transmitter. So a line
       that is read while the command still goes out cannot be its answer. */
    uint32_t count = atc_look(handle);
    uint32_t taken;
    bool     running;

    atc_sent(handle);
    atc_trace(handle);
    running = (handle->priv.step >= (uint8_t)ATC_STEP_COMMAND);

    /* Only what was there at the start, so a line that never rests keeps nobody here. */
    while (count > 0U)
    {
        taken = (handle->priv.left > 0U) ? atc_bytes(handle, count) : atc_text(handle, count);
        count -= taken;

        /* A handler may have taken so long that the rest is written over. And what is behind
           the end of a command is for the next pass: after CONNECT it may be for atc_raw(). */
        if ((atc_look(handle) < count) || (running && (handle->priv.step < (uint8_t)ATC_STEP_COMMAND)))
        {
            count = 0U;
        }
    }

    /* Last, so an answer that is there counts, however late the look at it. */
    if (atc_late(handle))
    {
        /* Raw bytes that do not come may never have been meant. A length with a bit wrong
           would swallow every line from here on. */
        if (handle->priv.left > 0U)
        {
            handle->priv.left     = 0U;
            handle->priv.line_len = 0U;
        }

        atc_end(handle, atc_sending(handle) ? ATC_ERR_UART : ATC_ERR_TIMEOUT);
    }
}

/*****************************************************************************************************/
/**
 * @brief Go on to the next step of the job once the transmitter is done with this one.
 *
 * @param[in,out] handle  Handle that the caller has claimed.
 */
static void atc_sent(atc_t *handle)
{
    if (handle->priv.huart->gState == HAL_UART_STATE_READY)
    {
        switch (handle->priv.step)
        {
            case (uint8_t)ATC_STEP_COMMAND:
                handle->priv.step  = (uint8_t)ATC_STEP_END;
                handle->priv.start = HAL_GetTick();

                if (!atc_transmit(handle, ATC_LINE_END, ATC_LINE_END_LEN))
                {
                    atc_end(handle, ATC_ERR_UART);
                }
                break;

            case (uint8_t)ATC_STEP_END:
                handle->priv.step  = (uint8_t)((handle->priv.job.data != NULL) ? ATC_STEP_PROMPT
                                                                               : ATC_STEP_ANSWER);
                /* The module's time begins only now, so a slow loop takes nothing from it. */
                handle->priv.start = HAL_GetTick();
                break;

            case (uint8_t)ATC_STEP_DATA:
                handle->priv.step = (uint8_t)ATC_STEP_ANSWER;
                break;

            default:
                /* Nothing of ours goes out. */
                break;
        }
    }
}

/*****************************************************************************************************/
/**
 * @brief See whether the job has used up its time.
 *
 * @param[in] handle  Handle that the caller has claimed.
 * @return true when it has. Without a job there is no time.
 */
static bool atc_late(const atc_t *handle)
{
    uint32_t elapsed = HAL_GetTick() - handle->priv.start;
    uint32_t limit   = handle->priv.job.timeout;

    if ((handle->priv.step == (uint8_t)ATC_STEP_COMMAND) || (handle->priv.step == (uint8_t)ATC_STEP_END))
    {
        /* Nothing the module has to do yet. */
        limit = ATC_WRITE_MS;
    }

    /* Two steps, as a sum could run over. */
    return (handle->priv.step >= (uint8_t)ATC_STEP_COMMAND) && (limit != HAL_MAX_DELAY) &&
           (elapsed > limit) && ((elapsed - limit) > handle->priv.wire);
}

/*****************************************************************************************************/
/**
 * @brief See whether some of the job is still on its way out.
 *
 * @param[in] handle  Handle that the caller has claimed.
 * @return true when it is.
 */
static bool atc_sending(const atc_t *handle)
{
    return (handle->priv.step == (uint8_t)ATC_STEP_COMMAND) ||
           (handle->priv.step == (uint8_t)ATC_STEP_END) || (handle->priv.step == (uint8_t)ATC_STEP_DATA);
}

/*****************************************************************************************************/
/**
 * @brief Read text, up to the first thing that somebody was given.
 *
 * @param[in,out] handle  Handle that the caller has claimed.
 * @param[in]     count   The bytes there are, 1 at least.
 * @return How many were read.
 */
static uint32_t atc_text(atc_t *handle, uint32_t count)
{
    uint32_t taken  = 0U;
    bool     handed = false;
    char     c;

    while ((taken < count) && !handed)
    {
        c = (char)handle->priv.ring[handle->priv.tail];
        atc_consume(handle, 1U);
        taken++;
        handed = atc_char(handle, c);
    }

    return taken;
}

/*****************************************************************************************************/
/**
 * @brief Take one character into the line, and read the line once it ends.
 *
 * @param[in,out] handle  Handle that the caller has claimed.
 * @param[in]     c       The character.
 * @return true when it ended a line, a command, or what is in front of raw bytes.
 */
static bool atc_char(atc_t *handle, char c)
{
    bool ended = false;

    if ((c == '\r') || (c == '\n'))
    {
        /* Raw bytes behind this line begin after the '\n' that comes with a '\r'. */
        handle->priv.skip = (c == '\r');

        /* A line has an end in front of it as well, so most of them end nothing. */
        if (handle->priv.line_len > 0U)
        {
            ended = true;

            if (!atc_header(handle, true))
            {
                atc_line(handle);
            }
        }
    }
    else if ((handle->priv.line_len == 0U) && (handle->priv.step == (uint8_t)ATC_STEP_PROMPT) &&
             ((c == '>') || (c == '@')))
    {
        /* A prompt has no end of its own. */
        atc_prompted(handle);
    }
    else if ((handle->priv.line_len == 0U) && (handle->priv.step == (uint8_t)ATC_STEP_ANSWER) &&
             (c == '>') && (strcmp(handle->priv.job.expect, ">") == 0))
    {
        /* Expected by itself: every byte from here on goes through, both ways. */
        handle->priv.skip = false;
        ended             = true;
        atc_end(handle, ATC_ERR_NONE);
    }
    else if ((c == '\0') || ((c == ' ') && (handle->priv.line_len == 0U)))
    {
        /* Noise, or the space some modules put after the prompt. */
    }
    else
    {
        handle->priv.line_cut = (handle->priv.line_len == (handle->priv.line_size - 1U));

        if (!handle->priv.line_cut)
        {
            handle->priv.line[handle->priv.line_len] = c;
            handle->priv.line_len++;
            handle->priv.line[handle->priv.line_len] = '\0';
        }

        /* Raw bytes may begin on the same line. */
        ended             = atc_header(handle, false);
        handle->priv.skip = false;
    }

    return ended;
}

/*****************************************************************************************************/
/**
 * @brief Hand on raw bytes, straight from the ring.
 *
 * @param[in,out] handle  Handle that the caller has claimed, with some still to come.
 * @param[in]     count   The bytes there are, 1 at least.
 * @return How many were read.
 */
static uint32_t atc_bytes(atc_t *handle, uint32_t count)
{
    uint32_t taken = (uint32_t)handle->priv.ring_size - handle->priv.tail;

    if (handle->priv.skip && (handle->priv.ring[handle->priv.tail] == (uint8_t)'\n'))
    {
        /* The second half of the line end. */
        taken = 1U;
        atc_consume(handle, taken);
    }
    else
    {
        taken = (count < taken) ? count : taken;
        taken = (handle->priv.left < taken) ? handle->priv.left : taken;

        handle->priv.left -= (handle->priv.left != ATC_ENDLESS) ? taken : 0U;
        atc_hand(handle, handle->priv.reader, &handle->priv.ring[handle->priv.tail], (uint16_t)taken);
        handle->priv.offset += taken;

        /* Read only now, so bytes that were written over while the handler had them are
           found missing. After a loss nothing is left to mark. */
        if (atc_look(handle) >= taken)
        {
            atc_consume(handle, taken);

            if (handle->priv.left == 0U)
            {
                handle->priv.line_len = 0U;
            }
        }
    }

    handle->priv.skip = false;

    return taken;
}

/*****************************************************************************************************/
/**
 * @brief See whether raw bytes follow what is in the line, and get ready for them.
 *
 * @param[in,out] handle  Handle that the caller has claimed.
 * @param[in]     ended   true when the line is whole, false when more of it may come.
 * @return true when they do.
 */
static bool atc_header(atc_t *handle, bool ended)
{
    bool     found = false;
    uint32_t len;
    uint16_t i;

    for (i = 0U; (i < handle->priv.event_count) && !found; i++)
    {
        if (atc_match(handle->priv.events[i].pattern, handle->priv.line, ended, &len) &&
            (len != ATC_NO_LEN))
        {
            found               = true;
            handle->priv.offset = 0U;
            handle->priv.left   = len;
            handle->priv.reader = handle->priv.events[i].handler;
        }
    }

    /* None at all: said at once, as no byte will come to say it with. */
    if (found && (handle->priv.left == 0U))
    {
        atc_hand(handle, handle->priv.reader, &handle->priv.ring[handle->priv.tail], 0U);
        handle->priv.line_len = 0U;
    }

    return found;
}

/*****************************************************************************************************/
/**
 * @brief Send the data the module has asked for.
 *
 * @param[in,out] handle  Handle with a job at ATC_STEP_PROMPT.
 */
static void atc_prompted(atc_t *handle)
{
    handle->priv.step = (uint8_t)ATC_STEP_DATA;

    if (!atc_transmit(handle, handle->priv.job.data, handle->priv.job.len))
    {
        atc_end(handle, ATC_ERR_UART);
    }
}

/*****************************************************************************************************/
/**
 * @brief Give a whole line to whom it belongs.
 *
 * @param[in,out] handle  Handle that the caller has claimed, with a line.
 */
static void atc_line(atc_t *handle)
{
    /* Until the command is out, nothing that comes is its answer. */
    bool out = (handle->priv.step >= (uint8_t)ATC_STEP_PROMPT);

    if (atc_echo(handle))
    {
        /* The module repeats the command, until ATE0 says not to. */
    }
    else if (out && atc_answer(handle))
    {
        /* It moved the command on. */
    }
    else if (atc_event(handle))
    {
        /* The module sent it by itself, and a handler has it. */
    }
    else if (out)
    {
        atc_keep(handle);
    }
    else
    {
        /* Nobody waits for it. */
    }

    handle->priv.line_len = 0U;
}

/*****************************************************************************************************/
/**
 * @brief See whether a line is the command that runs, sent back.
 *
 * @param[in] handle  Handle with a line.
 * @return true when it is.
 */
static bool atc_echo(const atc_t *handle)
{
    const char *command = handle->priv.job.command;

    /* A command can be longer than the room for a line. */
    return (handle->priv.step >= (uint8_t)ATC_STEP_COMMAND) && (command != NULL) &&
           (strncmp(command, handle->priv.line, handle->priv.line_len) == 0) &&
           (handle->priv.line_cut || (command[handle->priv.line_len] == '\0'));
}

/*****************************************************************************************************/
/**
 * @brief See whether a line moves the command on, and end the command with the last one it needs.
 *
 * @param[in,out] handle  Handle with a command that is out, and a line.
 * @return true when it does.
 */
static bool atc_answer(atc_t *handle)
{
    const char *line = handle->priv.line;
    bool       moved = true;

    if (strcmp(line, "OK") == 0)
    {
        handle->priv.ok = true;
        (void)atc_expected(handle);
    }
    else if (atc_find(ATC_FAILED, line) != NULL)
    {
        /* Kept, as +CME ERROR: says why. */
        atc_keep(handle);
        atc_end(handle, ATC_ERR_ERROR);
    }
    else if ((handle->priv.step == (uint8_t)ATC_STEP_PROMPT) && (atc_find(ATC_PROMPTS, line) != NULL))
    {
        atc_prompted(handle);
    }
    else if (atc_expected(handle))
    {
        atc_keep(handle);
    }
    else
    {
        moved = false;
    }

    /* A line such as +CIPOPEN: comes before the OK or after it, even from one module: SIM7600
       does one for TCP and the other for UDP. So it is over when both have come. */
    if ((handle->priv.step == (uint8_t)ATC_STEP_ANSWER) && handle->priv.found &&
        (handle->priv.ok || !handle->priv.found_needs))
    {
        atc_end(handle, handle->priv.found_result);
    }

    return moved;
}

/*****************************************************************************************************/
/**
 * @brief See whether a line is what the command expects.
 *
 * @param[in,out] handle  Handle with a command that is out, and a line.
 * @return true when it is.
 */
static bool atc_expected(atc_t *handle)
{
    const char *expect = handle->priv.job.expect;
    const char *found  = NULL;

    /* One that comes before the data is not about the data, and the first one counts. */
    if ((handle->priv.step == (uint8_t)ATC_STEP_ANSWER) && !handle->priv.found)
    {
        found = atc_find(expect, handle->priv.line);
    }

    if (found != NULL)
    {
        /* The first pattern is what the caller hopes for. A line of words, such as SEND OK, is
           a result of its own. One with a sign in front is information, and has an OK too. */
        handle->priv.found        = true;
        handle->priv.found_needs  = (isalnum((unsigned char)*found) == 0) && (*found != '<');
        handle->priv.found_result = (found == expect) ? ATC_ERR_NONE : ATC_ERR_ERROR;
    }

    return (found != NULL);
}

/*****************************************************************************************************/
/**
 * @brief Add the line to the answer.
 *
 * @param[in,out] handle  Handle with a command, and a line.
 */
static void atc_keep(atc_t *handle)
{
    uint16_t i;

    if (handle->priv.job.size > 0U)
    {
        if (handle->priv.answer_len > 0U)
        {
            atc_put(handle, '\n');
        }

        for (i = 0U; i < handle->priv.line_len; i++)
        {
            atc_put(handle, handle->priv.line[i]);
        }

        handle->priv.cut = handle->priv.cut || handle->priv.line_cut;
    }
}

/*****************************************************************************************************/
/**
 * @brief Add one character to the answer, if there is room.
 *
 * @param[in,out] handle  Handle with a command that has room for an answer.
 * @param[in]     c       The character.
 */
static void atc_put(atc_t *handle, char c)
{
    if ((handle->priv.answer_len + 1U) < handle->priv.job.size)
    {
        handle->priv.job.answer[handle->priv.answer_len] = c;
        handle->priv.answer_len++;
        handle->priv.job.answer[handle->priv.answer_len] = '\0';
    }
    else
    {
        handle->priv.cut = true;
    }
}

/*****************************************************************************************************/
/**
 * @brief Give the line to the first event it fits.
 *
 * @param[in,out] handle  Handle that the caller has claimed, with a line.
 * @return true when one took it.
 */
static bool atc_event(atc_t *handle)
{
    const char *line  = handle->priv.line;
    size_t     own    = atc_own(handle);
    bool       taken  = false;
    const char *pattern;
    uint32_t   len;
    uint16_t   i;

    for (i = 0U; (i < handle->priv.event_count) && !taken; i++)
    {
        pattern = handle->priv.events[i].pattern;
        taken   = atc_match(pattern, line, true, &len);

        /* +CREG: after AT+CREG? is the answer, though it is an event at other times. An
           event that says more than the name, +CIPRXGET: 1, after AT+CIPRXGET=2, still is one. */
        if (taken && (own > 0U))
        {
            taken = (strncmp(pattern, line, own) == 0);

            if (taken)
            {
                pattern += own;
                pattern += strspn(pattern, ": ");
                taken    = (*pattern != '\0') && (*pattern != '<');
            }
        }

        if (taken)
        {
            atc_hand(handle, handle->priv.events[i].handler, NULL, 0U);
        }
    }

    return taken;
}

/*****************************************************************************************************/
/**
 * @brief See whether a line has the name of the command that runs, as "+CSQ: 27,99" has after "AT+CSQ".
 *
 * @param[in] handle  Handle with a line.
 * @return The length of the name, 0 for a line that does not have it, and without a command.
 */
static size_t atc_own(const atc_t *handle)
{
    const char *name = handle->priv.job.command;
    size_t     len   = 0U;

    if ((handle->priv.step >= (uint8_t)ATC_STEP_PROMPT) && (name != NULL) &&
        (strncmp(name, ATC_PREFIX, ATC_PREFIX_LEN) == 0))
    {
        name += ATC_PREFIX_LEN;
        len   = strcspn(name, "=?");

        if ((strncmp(handle->priv.line, name, len) != 0) || (handle->priv.line[len] != ':'))
        {
            len = 0U;
        }
    }

    return len;
}

/*****************************************************************************************************/
/**
 * @brief Call a handler.
 *
 * @param[in,out] handle   Handle that the caller has claimed, with a line.
 * @param[in]     handler  Whom to call.
 * @param[in]     data     Raw bytes, NULL for the line alone.
 * @param[in]     len      How many.
 */
static void atc_hand(atc_t *handle, atc_handler_t handler, const uint8_t *data, uint16_t len)
{
    const atc_message_t message = {handle->priv.line, data, len,
                                   (data != NULL) ? handle->priv.offset : 0U, handle->priv.left};

    handler(handle, &message);
}

/*****************************************************************************************************/
/**
 * @brief Find the first of several patterns that a line fits.
 *
 * @param[in] patterns  The patterns, a '|' between two.
 * @param[in] line      The line.
 * @return Where that pattern begins, or NULL when none fits.
 */
static const char *atc_find(const char *patterns, const char *line)
{
    const char *pattern = patterns;
    const char *found   = NULL;
    uint32_t   len;

    while ((*pattern != '\0') && (found == NULL))
    {
        if (atc_match(pattern, line, true, &len))
        {
            found = pattern;
        }
        else
        {
            pattern += strcspn(pattern, "|");
            pattern += strspn(pattern, "|");
        }
    }

    return found;
}

/*****************************************************************************************************/
/**
 * @brief Compare a line with a pattern. See atc_event_t for how one is written.
 *
 * @param[in]  pattern  The pattern, up to a '|' or its end.
 * @param[in]  line     The line, or as much of it as has come.
 * @param[in]  ended    true when the line is whole.
 * @param[out] len      The number at <len>, ATC_NO_LEN without one.
 * @return true when it fits.
 */
static bool atc_match(const char *pattern, const char *line, bool ended, uint32_t *len)
{
    bool fits  = true;
    bool whole = false;

    *len = ATC_NO_LEN;

    while (fits && (*pattern != '\0') && (*pattern != '|'))
    {
        if (*pattern == '<')
        {
            whole = (strncmp(pattern, ATC_LEN, ATC_LEN_LEN) == 0);
            pattern += strcspn(pattern, ">");
            pattern += strspn(pattern, ">");

            if (whole)
            {
                /* A number and nothing else, so 0,5 is not a length of 0. */
                fits = (isdigit((unsigned char)*line) != 0);
                *len = 0U;

                /* Not strtoul(), which brings 400 bytes of RAM into the build. */
                while (isdigit((unsigned char)*line) != 0)
                {
                    *len = (*len * 10U) + (uint32_t)(*line - '0');
                    line++;
                }
            }
            else
            {
                /* Up to the character the pattern goes on with, or the end. */
                while ((*line != '\0') && (*line != *pattern))
                {
                    line++;
                }
            }

            /* The last of a line is not known before its end. */
            fits = fits && (ended || ((*pattern != '\0') && (*pattern != '|')));
        }
        else
        {
            fits  = (*pattern == *line);
            whole = (isalnum((unsigned char)*pattern) != 0);
            pattern++;
            line += fits ? 1 : 0;
        }
    }

    /* CONNECT is not CONNECT FAIL, and 0,1 is not 0,10. */
    return fits && (!whole || (*line == '\0'));
}

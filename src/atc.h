/**
 * @file        atc.h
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

#ifndef ATC_H
#define ATC_H

/*
 * ****************************************************************************************************
 * Includes
 * ****************************************************************************************************
*/

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "main.h"
#include "osal.h"
#include "atc_version.h"

#ifdef __cplusplus
extern "C"
{
#endif

/*
 * ****************************************************************************************************
 * Macros
 * ****************************************************************************************************
*/

/** The smallest memory atc_init() takes. Half of it receives, half holds one line. */
#define ATC_SIZE_MIN            64U

/*
 * ****************************************************************************************************
 * Types
 * ****************************************************************************************************
*/

/*****************************************************************************************************/
/**
 * @brief What a call returns.
 */
typedef enum
{
    ATC_ERR_NONE    = 0, /**< Done, or a job was started.                                      */
    ATC_ERR_INVALID = 1, /**< No init, a UART that does not fit, or arguments out of range.    */
    ATC_ERR_BUSY    = 2, /**< A command runs, atc_raw() is on, or a handler made the call.     */
    ATC_ERR_UART    = 3, /**< The command did not go out.                                      */
    ATC_ERR_TIMEOUT = 4, /**< What was expected did not come in time.                          */
    ATC_ERR_ERROR   = 5, /**< The module said ERROR, or another line that means it failed.     */
    ATC_ERR_SIZE    = 6, /**< It worked, but the answer was longer than its room, and is cut.  */
    ATC_ERR_LOST    = 7, /**< Bytes were lost on the way in, so the answer is not to be used.  */
    ATC_ERR_MUTEX   = 8, /**< The RTOS could not create or take the mutex.                     */

} atc_err_t;

/*****************************************************************************************************/
/**
 * @brief One module on one UART. Its members are further down.
 */
typedef struct atc atc_t;

/*****************************************************************************************************/
/**
 * @brief What a handler is given: a line, or some of the bytes that follow one.
 */
typedef struct
{
    const char    *line;  /**< The line, without its end. With bytes, the text in front of them. */
    const uint8_t *data;  /**< The bytes, NULL for a line alone. Copy what you keep.             */
    uint16_t      len;    /**< How many are here.                                                */
    uint32_t      offset; /**< How many came before these. 0 with the first ones.                */
    uint32_t      left;   /**< How many more come after these. 0 with the last ones, UINT32_MAX in
                               atc_raw(), which has no end.                                      */

} atc_message_t;

/*****************************************************************************************************/
/**
 * @brief A function of yours for lines the module sends by itself. Keep it short.
 */
typedef void (*atc_handler_t)(atc_t *handle, const atc_message_t *message);

/*****************************************************************************************************/
/**
 * @brief One row of the table of events: what a line looks like, and who gets it.
 *
 * A pattern is written as the manual writes the line. A name in < > stands for any text, and <len>
 * for how many raw bytes follow. One that ends in a letter or a digit has to be the whole line. One
 * that ends in anything else, such as "+CMTI:", is how the line begins. The last row of a table is
 * { NULL, NULL }.
 */
typedef struct
{
    const char    *pattern; /**< "+CMTI:", "RING" or "+IPD,<id>,<len>:". NULL ends the table. */
    atc_handler_t handler;  /**< Called for every line that fits.                             */

} atc_event_t;

/*****************************************************************************************************/
/**
 * @brief A command, as the call gave it.
 */
typedef struct
{
    const char    *command; /**< The command, NULL to wait only.                  */
    const uint8_t *data;    /**< What goes out after the prompt, NULL for none.   */
    uint16_t      len;      /**< How many bytes.                                  */
    const char    *expect;  /**< What ends it.                                    */
    char          *answer;  /**< Where the lines go, NULL for nowhere.            */
    size_t        size;     /**< The room there.                                  */
    uint32_t      timeout;  /**< Milliseconds the module may take.                */

} atc_job_t;

/*****************************************************************************************************/
/**
 * @brief What you may read.
 */
typedef struct
{
    uint32_t lost; /**< How often bytes were lost, as for a loop too slow for the memory. */

} atc_data_t;

/*****************************************************************************************************/
/**
 * @brief What the library keeps for itself. Not yours to read or to change.
 */
typedef struct
{
    UART_HandleTypeDef *huart;       /**< The UART. NULL until atc_init() has worked.           */
    bool               ready;        /**< It receives: set up, and not stopped.                 */
    osal_mutex_t       mutex;        /**< Lets one waiting call have the module at a time.      */
    const atc_event_t  *events;      /**< The table of events.                                  */
    uint16_t           event_count;  /**< Its rows, without the last one.                       */

    uint8_t            *ring;        /**< What comes in, written round and round.               */
    uint16_t           ring_size;    /**< Its size.                                             */
    uint16_t           begin;        /**< Where in it the reception under way began.            */
    uint16_t           end;          /**< And where it ends.                                    */
    uint16_t           head;         /**< Where the next byte came at the last look.            */
    uint16_t           tail;         /**< The next byte to read.                                */
    uint32_t           unread;       /**< Bytes from tail to head.                              */
    uint32_t           traced;       /**< Those of them that atc_trace_cb() has seen.           */
    __IO uint32_t      laps;         /**< Times the ring was full, from atc_irq().              */
    uint32_t           laps_seen;    /**< Times the reader saw it start over.                   */

    char               *line;        /**< The line coming in.                                   */
    uint16_t           line_size;    /**< The room for it, with its end.                        */
    uint16_t           line_len;     /**< Characters in it.                                     */
    bool               line_cut;     /**< It was longer than its room.                          */
    uint32_t           offset;       /**< Raw bytes that have come.                             */
    uint32_t           left;         /**< Raw bytes still to come, 0 in text.                   */
    bool               skip;         /**< The second half of a line end may be in front of them. */
    atc_handler_t      reader;       /**< Who gets them.                                        */

    atc_job_t          job;          /**< The command.                                          */
    __IO uint8_t       step;         /**< What it is doing.                                     */
    __IO bool          claimed;      /**< Somebody reads what came in, or begins a command.     */
    bool               waited;       /**< It is one a call waits for.                           */
    bool               ok;           /**< OK has come.                                          */
    bool               found;        /**< What is expected has come.                            */
    bool               found_needs;  /**< It is over only with an OK as well.                   */
    atc_err_t          found_result; /**< What it means.                                        */
    bool               cut;          /**< The answer did not fit.                               */
    bool               lost;         /**< Bytes were lost meanwhile.                            */
    size_t             answer_len;   /**< Characters in the answer.                             */
    uint32_t           start;        /**< HAL_GetTick() when the module's time began.           */
    uint32_t           wire;         /**< Milliseconds the command and its data take to go out. */
    atc_err_t          result;       /**< How the last one ended.                               */

} atc_priv_t;

/*****************************************************************************************************/
/**
 * @brief One module on one UART. Declare one for each and hand it to atc_init().
 */
struct atc
{
    atc_data_t data; /**< What you may read. */
    atc_priv_t priv; /**< The library's own. */

};

/*
 * ****************************************************************************************************
 * Public function prototypes
 * ****************************************************************************************************
*/

/*****************************************************************************************************/
/**
 * @brief Set up a UART for AT commands, and start to receive into memory.
 */
atc_err_t atc_init(atc_t *handle, UART_HandleTypeDef *huart, uint8_t *memory, uint16_t size);

/*****************************************************************************************************/
/**
 * @brief Stop to receive, before Stop mode, or before the UART gets another baud rate.
 */
atc_err_t atc_stop(atc_t *handle);

/*****************************************************************************************************/
/**
 * @brief Receive again after atc_stop().
 */
atc_err_t atc_start(atc_t *handle);

/*****************************************************************************************************/
/**
 * @brief Say who gets the lines the module sends by itself.
 */
void atc_set_events(atc_t *handle, const atc_event_t *events);

/*****************************************************************************************************/
/**
 * @brief Keep the receiver going. Call it from HAL_UARTEx_RxEventCallback().
 */
void atc_irq(atc_t *handle, uint16_t size);

/*****************************************************************************************************/
/**
 * @brief Send a command, and wait for what is expected.
 */
atc_err_t atc_command(atc_t *handle, const char *command, const char *expect, char *answer,
                      size_t size, uint32_t timeout_ms);

/*****************************************************************************************************/
/**
 * @brief Send a command, bytes once the module asks for them, and wait for what is expected.
 */
atc_err_t atc_command_data(atc_t *handle, const char *command, const void *data, uint16_t len,
                           const char *expect, char *answer, size_t size, uint32_t timeout_ms);

/*****************************************************************************************************/
/**
 * @brief atc_command() as a job. Returns at once, and atc_process() moves it on.
 */
atc_err_t atc_command_nb(atc_t *handle, const char *command, const char *expect, char *answer,
                         size_t size, uint32_t timeout_ms);

/*****************************************************************************************************/
/**
 * @brief atc_command_data() as a job. Returns at once, and atc_process() moves it on.
 */
atc_err_t atc_command_data_nb(atc_t *handle, const char *command, const void *data, uint16_t len,
                              const char *expect, char *answer, size_t size, uint32_t timeout_ms);

/*****************************************************************************************************/
/**
 * @brief Read what came in, call the handlers, move the job on, and say how it goes.
 */
atc_err_t atc_process(atc_t *handle);

/*****************************************************************************************************/
/**
 * @brief Send text as it is, and wait for nothing but its end. For an answer of your own.
 */
atc_err_t atc_write(atc_t *handle, const char *text);

/*****************************************************************************************************/
/**
 * @brief Send bytes as they are, and wait for nothing but their end.
 */
atc_err_t atc_write_data(atc_t *handle, const void *data, uint16_t len);

/*****************************************************************************************************/
/**
 * @brief Give every byte that comes to one handler as it is, until it is called with NULL.
 */
atc_err_t atc_raw(atc_t *handle, atc_handler_t handler);

/*****************************************************************************************************/
/**
 * @brief See every byte that goes out and comes in. Does nothing until you write your own.
 */
void atc_trace_cb(atc_t *handle, bool sent, const uint8_t *data, uint16_t len);

#ifdef __cplusplus
}
#endif

#endif /* ATC_H */

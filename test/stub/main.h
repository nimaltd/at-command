/**
 * @file        main.h
 * @brief       Host stub standing in for the CubeMX generated main.h and the HAL.
 *
 * @author      Nima Askari (NimaLTD)
 * @website     https://nimaltd.com
 * @email       nima.askari@gmail.com
 * @github      https://www.github.com/nimaltd
 *
 * @copyright   (c) 2026 Nima Askari (NimaLTD)
 *              SPDX-License-Identifier: Apache-2.0
 *              See LICENSE.md in the project root for the full license text.
 *
 * @note        This file exists only so the library can be compiled and tested
 *              on a PC. It is not part of the shipped library, and it is never
 *              on the include path of a real STM32 build. test_atc.c plays the
 *              UART and the modem behind it.
 */

#ifndef MAIN_H
#define MAIN_H

/*
 * ****************************************************************************************************
 * Includes
 * ****************************************************************************************************
*/

#include <stdint.h>

/*
 * ****************************************************************************************************
 * Macros
 * ****************************************************************************************************
*/

/* CMSIS spells volatile this way. */
#define __IO                    volatile

/* As the HAL defines it with USE_FULL_ASSERT set, so the tests see a NULL
   argument stopped. The tests define assert_failed(). */
#define assert_param(expr)      ((expr) ? (void)0U : assert_failed((uint8_t *)__FILE__, __LINE__))

#define HAL_MAX_DELAY           0xFFFFFFFFU

/* The values the STM32G4 has. */
#define HAL_UART_STATE_READY    0x00000020U
#define HAL_UART_STATE_BUSY_TX  0x00000021U
#define HAL_UART_STATE_BUSY_RX  0x00000022U
#define UART_IT_PE              0x00000028U
#define UART_IT_ERR             0x00000060U
#define DMA_NORMAL              0x00000000U
#define DMA_CIRCULAR            0x00000020U

/* A HAL from before these had names is played with OLD_HAL. */
#ifndef OLD_HAL
#define HAL_UART_RXEVENT_TC     0x00000000U
#define HAL_UART_RXEVENT_HT     0x00000001U
#define HAL_UART_RXEVENT_IDLE   0x00000002U
#endif

#define __HAL_UART_DISABLE_IT(h, it)    uart_disable_it((h), (it))
#define __HAL_DMA_GET_COUNTER(h)        dma_counter(h)

/* As the HAL defines it. The tests have an atc_trace_cb() of their own. */
#define __weak                  __attribute__((weak))

/*
 * ****************************************************************************************************
 * Types
 * ****************************************************************************************************
*/

/*****************************************************************************************************/
/**
 * @brief What HAL functions return.
 */
typedef enum
{
    HAL_OK      = 0, /**< Done.    */
    HAL_ERROR   = 1, /**< Refused. */
    HAL_BUSY    = 2, /**< Busy.    */
    HAL_TIMEOUT = 3, /**< Late.    */

} HAL_StatusTypeDef;

/*****************************************************************************************************/
/**
 * @brief The settings of a UART the library looks at.
 */
typedef struct
{
    uint32_t BaudRate; /**< Bits a second. */

} UART_InitTypeDef;

/*****************************************************************************************************/
/**
 * @brief The settings of a DMA channel the library looks at.
 */
typedef struct
{
    uint32_t Mode; /**< DMA_NORMAL or DMA_CIRCULAR. */

} DMA_InitTypeDef;

/*****************************************************************************************************/
/**
 * @brief The HAL's handle of a DMA channel.
 */
typedef struct
{
    DMA_InitTypeDef Init;    /**< Its settings.                                     */
    uint32_t        Counter; /**< Bytes still to move. A register of the real one.  */

} DMA_HandleTypeDef;

/*****************************************************************************************************/
/**
 * @brief The HAL's handle of a UART.
 */
typedef struct
{
    UART_InitTypeDef  Init;        /**< Its settings.                             */
    __IO uint32_t     gState;      /**< HAL_UART_STATE_BUSY_TX while it sends.    */
    __IO uint32_t     RxState;     /**< HAL_UART_STATE_BUSY_RX while it receives. */
    uint16_t          RxXferSize;  /**< Bytes this reception has room for.        */
    __IO uint16_t     RxXferCount; /**< Bytes still to come, without a DMA.       */
#ifndef OLD_HAL
    __IO uint32_t     RxEventType; /**< What the callback is called for.          */
#endif
    DMA_HandleTypeDef *hdmatx;     /**< The DMA that sends, or NULL.              */
    DMA_HandleTypeDef *hdmarx;     /**< The DMA that receives, or NULL.           */

} UART_HandleTypeDef;

/*
 * ****************************************************************************************************
 * Public function prototypes
 * ****************************************************************************************************
*/

/*****************************************************************************************************/
/**
 * @brief Where a failed assert_param lands. The tests define it.
 */
void assert_failed(uint8_t *file, uint32_t line);

/*****************************************************************************************************/
/**
 * @brief The current tick, from the clock of the tests.
 */
uint32_t HAL_GetTick(void);

/*****************************************************************************************************/
/**
 * @brief For the real osal only, when CI compiles atc against it. The tests never call it.
 */
void HAL_Delay(uint32_t Delay);

/*****************************************************************************************************/
/**
 * @brief For the real osal only, when CI compiles atc against it. The tests never call it.
 */
uint32_t __get_IPSR(void);

/*****************************************************************************************************/
/**
 * @brief PRIMASK, 1 while every interrupt is masked.
 */
uint32_t __get_PRIMASK(void);

/*****************************************************************************************************/
/**
 * @brief Set PRIMASK.
 */
void __set_PRIMASK(uint32_t priMask);

/*****************************************************************************************************/
/**
 * @brief Mask every interrupt.
 */
void __disable_irq(void);

/*****************************************************************************************************/
/**
 * @brief Send by interrupt. The bytes are read as they go out.
 */
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *huart, const uint8_t *pData, uint16_t Size);

/*****************************************************************************************************/
/**
 * @brief Send by DMA.
 */
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *huart, const uint8_t *pData,
                                        uint16_t Size);

/*****************************************************************************************************/
/**
 * @brief Receive by DMA, until the memory is full or the line goes quiet.
 */
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *huart, uint8_t *pData,
                                               uint16_t Size);

/*****************************************************************************************************/
/**
 * @brief Receive by interrupt, until the memory is full or the line goes quiet.
 */
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_IT(UART_HandleTypeDef *huart, uint8_t *pData,
                                              uint16_t Size);

/*****************************************************************************************************/
/**
 * @brief Stop sending and receiving.
 */
HAL_StatusTypeDef HAL_UART_Abort(UART_HandleTypeDef *huart);

/*****************************************************************************************************/
/**
 * @brief Stop sending.
 */
HAL_StatusTypeDef HAL_UART_AbortTransmit(UART_HandleTypeDef *huart);

/*****************************************************************************************************/
/**
 * @brief Turn one of the UART's interrupts off, UART_IT_PE or UART_IT_ERR.
 */
void uart_disable_it(UART_HandleTypeDef *huart, uint32_t it);

/*****************************************************************************************************/
/**
 * @brief How many bytes a DMA has still to move.
 */
uint32_t dma_counter(const DMA_HandleTypeDef *hdma);

/*****************************************************************************************************/
/**
 * @brief Comes right when a command has ended, where another thread that gets in would hurt most.
 */
void atc_test_hook(void);
#define ATC_TEST_HOOK()         atc_test_hook()

#endif /* MAIN_H */

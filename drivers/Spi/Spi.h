/**
 * Spi.h
 *
 *  Created on: 2026
 *  Author    : Embedded Systems Team
 *
 *  Full-duplex SPI driver for STM32F401 (bare-metal, register-level).
 *
 *  Both Master and Slave use fully interrupt-driven, non-blocking transfers:
 *
 *  Master : Spi_StartMasterTransfer()  — TXEIE + RXNEIE driven.
 *             ISR feeds TxBuf bytes and collects RxBuf bytes.
 *             User callback fires from ISR when all bytes are exchanged.
 *
 *  Slave  : Spi_StartSlaveReception() — RXNEIE driven.
 *             Spi_SlavePreload()       — pre-loads DR before Master clocks.
 *             User callback fires from ISR when a full frame is received.
 */

#ifndef SPI_H
#define SPI_H

#include "Std_Types.h"

/* ========== Peripheral IDs ========== */
#define SPI_PERIPHERAL_1    1U
#define SPI_PERIPHERAL_2    2U

/* ========== Operating Modes ========== */
#define SPI_MODE_MASTER     1U
#define SPI_MODE_SLAVE      0U

/* ========== Baud Rate Prescaler (BR[2:0]) ========== */
#define SPI_BAUD_DIV_2      0U
#define SPI_BAUD_DIV_4      1U
#define SPI_BAUD_DIV_8      2U
#define SPI_BAUD_DIV_16     3U
#define SPI_BAUD_DIV_32     4U
#define SPI_BAUD_DIV_64     5U
#define SPI_BAUD_DIV_128    6U
#define SPI_BAUD_DIV_256    7U

/* ========== Frame Completion Callback ========== */
/**
 * Prototype for the function invoked (from SPI ISR) when a complete
 * frame has been received.
 * @param RxBuf   Pointer to the receive buffer
 * @param Length  Number of bytes received
 */
typedef void (*Spi_FrameCallback_t)(uint8 *RxBuf, uint8 Length);

/* ================================================================== */
/*  Core API                                                           */
/* ================================================================== */

/**
 * @brief  Initialise an SPI peripheral with the given mode and baud rate.
 * @param  SpiId    SPI_PERIPHERAL_1 or SPI_PERIPHERAL_2
 * @param  Mode     SPI_MODE_MASTER or SPI_MODE_SLAVE
 * @param  BaudDiv  SPI_BAUD_DIV_x  (ignored for Slave)
 */
void Spi_Init(uint8 SpiId, uint8 Mode, uint8 BaudDiv);

/* ================================================================== */
/*  Chip Select helpers  (Master only — PA4 as manual GPIO output)    */
/* ================================================================== */

/** @brief Assert CS line LOW to begin a transfer. */
void Spi_AssertCs(void);

/** @brief Deassert CS line HIGH to end a transfer. */
void Spi_DeassertCs(void);

/* ================================================================== */
/*  Master — Non-Blocking Async Transfer                               */
/* ================================================================== */

/**
 * @brief  Start an interrupt-driven full-duplex frame transfer.
 *
 *         CS is asserted automatically.  The ISR feeds TxBuf bytes on
 *         TXE events and stores received bytes into RxBuf on RXNE events.
 *         When all bytes are exchanged, the ISR deasserts CS, disables
 *         its own interrupts, and invokes Callback(RxBuf, Length).
 *         The main loop is NOT blocked.
 *
 * @param  SpiId     SPI_PERIPHERAL_1 or SPI_PERIPHERAL_2
 * @param  TxBuf     Transmit buffer (must remain valid until Callback)
 * @param  RxBuf     Receive buffer
 * @param  Length    Number of bytes to exchange
 * @param  Callback  Called from ISR on completion (may be NULL)
 */
void Spi_StartMasterTransfer(uint8 SpiId, const uint8 *TxBuf, uint8 *RxBuf,
                              uint8 Length, Spi_FrameCallback_t Callback);

/**
 * @brief  Query whether a master transfer is currently in progress.
 * @return TRUE if busy, FALSE if idle.
 */
boolean Spi_IsMasterBusy(void);

/* ================================================================== */
/*  Slave — Non-Blocking Async Reception                               */
/* ================================================================== */

/**
 * @brief  Pre-load the Slave TX shift register so data is ready before
 *         the Master initiates the transfer.
 *
 *         Byte 0 is written directly into DR.  The remaining bytes are
 *         loaded by the RXNE ISR as the Master clocks them out.
 *
 * @param  SpiId   SPI_PERIPHERAL_1 or SPI_PERIPHERAL_2
 * @param  TxBuf   Data the Slave will transmit (must remain valid until frame done)
 * @param  Length  Frame length in bytes
 */
void Spi_SlavePreload(uint8 SpiId, const uint8 *TxBuf, uint8 Length);

/**
 * @brief  Register a callback and start interrupt-driven Slave reception.
 *
 * @param  SpiId     SPI_PERIPHERAL_1 or SPI_PERIPHERAL_2
 * @param  Callback  Called from ISR when a complete frame is received
 * @param  RxBuf     Buffer where received bytes are stored
 * @param  Length    Expected frame length
 */
void Spi_StartSlaveReception(uint8 SpiId, Spi_FrameCallback_t Callback,
                              uint8 *RxBuf, uint8 Length);

#endif /* SPI_H */

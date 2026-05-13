/**
 * Spi_Registers.h
 *
 *  Created on: 2026
 *  Author    : Embedded Systems Team
 *
 *  STM32F401 SPI peripheral register map (bare-metal, no HAL).
 *  Internal to the SPI driver — do NOT include from application code.
 */

#ifndef SPI_REGISTERS_H
#define SPI_REGISTERS_H

#include "Std_Types.h"

/* ========== SPI Register Block ========== */
typedef struct {
    volatile uint32 CR1;        /* 0x00 — Control Register 1       */
    volatile uint32 CR2;        /* 0x04 — Control Register 2       */
    volatile uint32 SR;         /* 0x08 — Status Register          */
    volatile uint32 DR;         /* 0x0C — Data Register            */
    volatile uint32 CRCPR;      /* 0x10 — CRC Polynomial Register  */
    volatile uint32 RXCRCR;     /* 0x14 — RX CRC Register          */
    volatile uint32 TXCRCR;     /* 0x18 — TX CRC Register          */
    volatile uint32 I2SCFGR;    /* 0x1C — I2S Configuration        */
    volatile uint32 I2SPR;      /* 0x20 — I2S Prescaler            */
} Spi_RegMap_t;

/* ========== Base Addresses (APB2 / APB1) ========== */
#define SPI1_BASE_ADDR    0x40013000UL
#define SPI2_BASE_ADDR    0x40003800UL

/* ========== CR1 Bit Positions ========== */
#define SPI_CR1_CPHA        0U   /* Clock phase                  */
#define SPI_CR1_CPOL        1U   /* Clock polarity               */
#define SPI_CR1_MSTR        2U   /* Master selection             */
#define SPI_CR1_BR_POS      3U   /* Baud rate control [5:3]      */
#define SPI_CR1_SPE         6U   /* SPI enable                   */
#define SPI_CR1_LSBFIRST    7U   /* Frame format                 */
#define SPI_CR1_SSI         8U   /* Internal slave select        */
#define SPI_CR1_SSM         9U   /* Software slave management    */
#define SPI_CR1_RXONLY     10U   /* Receive only                 */
#define SPI_CR1_DFF        11U   /* Data frame format            */
#define SPI_CR1_CRCNEXT    12U   /* CRC transfer next            */
#define SPI_CR1_CRCEN      13U   /* Hardware CRC enable          */
#define SPI_CR1_BIDIOE     14U   /* Output enable in bidir. mode */
#define SPI_CR1_BIDIMODE   15U   /* Bidirectional data mode      */

/* ========== CR2 Bit Positions ========== */
#define SPI_CR2_RXDMAEN     0U   /* RX DMA enable                */
#define SPI_CR2_TXDMAEN     1U   /* TX DMA enable                */
#define SPI_CR2_SSOE        2U   /* SS output enable             */
#define SPI_CR2_FRF         4U   /* Frame format                 */
#define SPI_CR2_ERRIE       5U   /* Error interrupt enable       */
#define SPI_CR2_RXNEIE      6U   /* RX not empty interrupt enable*/
#define SPI_CR2_TXEIE       7U   /* TX empty interrupt enable    */

/* ========== SR Bit Positions ========== */
#define SPI_SR_RXNE         0U   /* Receive buffer not empty     */
#define SPI_SR_TXE          1U   /* Transmit buffer empty        */
#define SPI_SR_CHSIDE       2U   /* Channel side                 */
#define SPI_SR_UDR          3U   /* Underrun flag                */
#define SPI_SR_CRCERR       4U   /* CRC error flag               */
#define SPI_SR_MODF         5U   /* Mode fault                   */
#define SPI_SR_OVR          6U   /* Overrun flag                 */
#define SPI_SR_BSY          7U   /* Busy flag                    */
#define SPI_SR_FRE          8U   /* Frame format error           */

/* ========== NVIC IRQ Numbers (STM32F401) ========== */
#define SPI1_IRQ_NUM       35U
#define SPI2_IRQ_NUM       36U

/* ========== Register Access Macro ========== */
#define SPI_GET_PERIPH(id)   ((Spi_RegMap_t *)Spi_BaseAddrTable[(id) - 1U])

#endif /* SPI_REGISTERS_H */

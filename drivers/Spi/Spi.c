/**
 * Spi.c
 *
 *  Created on: 2026
 *  Author    : Embedded Systems Team
 *
 *  Full-duplex SPI driver for STM32F401 (bare-metal, register-level).
 *
 *  [NON-BLOCKING]
 *  Master : TXEIE + RXNEIE interrupts feed bytes and collect responses.
 *           Zero CPU polling of TXE/RXNE status registers.
 *  Slave  : RXNEIE interrupt receives bytes; pre-loaded TX shift register
 *           ensures data is ready before Master's first SCK edge.
 *
 *  The SPI1_IRQHandler dispatches to the correct role (Master or Slave)
 *  based on the internal Spi_MasterActive flag, then clears any OVR
 *  (overrun) condition to keep the peripheral in a consistent state.
 */

#include "Spi.h"
#include "Spi_Registers.h"
#include "Gpio.h"
#include "Nvic.h"
#include "Rcc.h"
#include "board_config.h"
#include "Bit_Math.h"

/* ================================================================== */
/*  Internal helpers                                                   */
/* ================================================================== */

/* Lookup table: SPI peripheral ID (1-based) → base address */
static const uint32 Spi_BaseAddrTable[2] = {
    SPI1_BASE_ADDR,
    SPI2_BASE_ADDR
};

/* ------------------------------------------------------------------ */
/*  Slave async context                                                */
/* ------------------------------------------------------------------ */
static volatile const uint8   *Spi_SlaveTxBuf   = (void*)0;
static volatile uint8          Spi_SlaveTxLen    = 0U;
static volatile uint8          Spi_SlaveTxIdx    = 0U;

static volatile uint8         *Spi_SlaveRxBuf   = (void*)0;
static volatile uint8          Spi_SlaveRxLen    = 0U;
static volatile uint8          Spi_SlaveRxIdx    = 0U;

static Spi_FrameCallback_t     Spi_SlaveCallback = (void*)0;

/* ------------------------------------------------------------------ */
/*  Master async context                                               */
/* ------------------------------------------------------------------ */
static const uint8            *Spi_MasterTxBuf   = (void*)0;
static       uint8            *Spi_MasterRxBuf   = (void*)0;
static volatile uint8          Spi_MasterLen      = 0U;
static volatile uint8          Spi_MasterTxIdx    = 0U;
static volatile uint8          Spi_MasterRxIdx    = 0U;
static Spi_FrameCallback_t     Spi_MasterCallback = (void*)0;
static volatile uint8          Spi_MasterActive   = 0U;   /* 0=idle, 1=transfer in progress */

/* ================================================================== */
/*  Critical section — save/restore PRIMASK for nestable protection   */
/* ================================================================== */
static inline uint32 Spi_EnterCritical(void) {
    uint32 primask;
    __asm volatile ("mrs %0, primask \n cpsid i" : "=r"(primask) :: "memory");
    return primask;
}

static inline void Spi_ExitCritical(uint32 primask) {
    __asm volatile ("msr primask, %0" :: "r"(primask) : "memory");
}

/* ================================================================== */
/*  CS (Chip Select) helpers                                           */
/* ================================================================== */

void Spi_AssertCs(void) {
    Gpio_WritePin(SPI_CS_PORT, SPI_CS_PIN, LOW);
}

void Spi_DeassertCs(void) {
    Gpio_WritePin(SPI_CS_PORT, SPI_CS_PIN, HIGH);
}

/* ================================================================== */
/*  Spi_Init                                                           */
/* ================================================================== */
void Spi_Init(uint8 SpiId, uint8 Mode, uint8 BaudDiv) {
    Spi_RegMap_t *spi = SPI_GET_PERIPH(SpiId);
    uint8 irqNum = (SpiId == SPI_PERIPHERAL_1) ? SPI1_IRQ_NUM : SPI2_IRQ_NUM;

    if (SpiId == SPI_PERIPHERAL_1) {
        Rcc_EnableClock(RCC_BUS_APB2, RCC_APB2_SPI1EN_BIT);

        Gpio_Init(SPI_SCK_PORT, SPI_SCK_PIN, GPIO_AF, GPIO_PUSH_PULL);
        Gpio_Init(SPI_MISO_PORT, SPI_MISO_PIN, GPIO_AF, GPIO_PUSH_PULL);
        Gpio_Init(SPI_MOSI_PORT, SPI_MOSI_PIN, GPIO_AF, GPIO_PUSH_PULL);
        Gpio_SetAF(SPI_SCK_PORT, SPI_SCK_PIN, SPI_GPIO_AF);
        Gpio_SetAF(SPI_MISO_PORT, SPI_MISO_PIN, SPI_GPIO_AF);
        Gpio_SetAF(SPI_MOSI_PORT, SPI_MOSI_PIN, SPI_GPIO_AF);
    }

    spi->CR1 = 0U;
    spi->CR2 = 0U;

    if (Mode == SPI_MODE_MASTER) {
        Gpio_Init(SPI_CS_PORT, SPI_CS_PIN, GPIO_OUTPUT, GPIO_PUSH_PULL);
        Spi_DeassertCs();

        spi->CR1 = (1U << SPI_CR1_MSTR)
                 | (1U << SPI_CR1_SSM)
                 | (1U << SPI_CR1_SSI)
                 | ((uint32)BaudDiv << SPI_CR1_BR_POS);
    } else {
        if (SpiId == SPI_PERIPHERAL_1) {
            Gpio_Init(SPI_CS_PORT, SPI_CS_PIN, GPIO_AF, GPIO_PULL_UP);
            Gpio_SetAF(SPI_CS_PORT, SPI_CS_PIN, SPI_GPIO_AF);
        }

        /* Slave mode, hardware NSS/CS, CPOL=0, CPHA=0, 8-bit, MSB first. */
        spi->CR1 = 0U;
    }

    Nvic_EnableIrq(irqNum);
    SET_BIT(spi->CR1, SPI_CR1_SPE);
}

/* ================================================================== */
/*  Spi_StartMasterTransfer  (Non-Blocking)                            */
/* ================================================================== */
void Spi_StartMasterTransfer(uint8 SpiId, const uint8 *TxBuf, uint8 *RxBuf,
                              uint8 Length, Spi_FrameCallback_t Callback) {
    Spi_RegMap_t *spi = SPI_GET_PERIPH(SpiId);

    uint32 pm = Spi_EnterCritical();

    /* Store transfer context for ISR use */
    Spi_MasterTxBuf    = TxBuf;
    Spi_MasterRxBuf    = RxBuf;
    Spi_MasterLen      = Length;
    Spi_MasterTxIdx    = 0U;
    Spi_MasterRxIdx    = 0U;
    Spi_MasterCallback = Callback;
    Spi_MasterActive   = 1U;

    /* Clear any stale OVR condition by reading DR then SR */
    { volatile uint8 tmp = (uint8)spi->DR; tmp = (uint8)spi->SR; (void)tmp; }

    /* Assert CS to select the Slave */
    Spi_AssertCs();

    /* Load the first byte to kick off the transfer */
    if (Length > 0U) {
        spi->DR = TxBuf[0];
        Spi_MasterTxIdx = 1U;
        
        /* Enable ONLY RXNEIE. 
         * The next TX byte will be fed inside the RXNE interrupt.
         * This introduces a natural software delay between bytes,
         * giving the Slave enough time to avoid byte-shifting underruns. */
        SET_BIT(spi->CR2, SPI_CR2_RXNEIE);
    } else {
        Spi_DeassertCs();
        Spi_MasterActive = 0U;
    }

    Spi_ExitCritical(pm);
}

/* ================================================================== */
/*  Spi_IsMasterBusy                                                   */
/* ================================================================== */
boolean Spi_IsMasterBusy(void) {
    return (Spi_MasterActive != 0U) ? TRUE : FALSE;
}

/* ================================================================== */
/*  Spi_SlavePreload                                                   */
/* ================================================================== */
void Spi_SlavePreload(uint8 SpiId, const uint8 *TxBuf, uint8 Length) {
    Spi_RegMap_t *spi = SPI_GET_PERIPH(SpiId);

    uint32 pm = Spi_EnterCritical();

    Spi_SlaveTxBuf = TxBuf;
    Spi_SlaveTxLen = Length;
    Spi_SlaveRxIdx = 0U;
    Spi_SlaveTxIdx = 1U;   /* Byte 0 goes into DR now; ISR loads bytes 1..N-1 */

    /* Pre-load byte 0 into the shift register if TXE is ready */
    if (READ_BIT(spi->SR, SPI_SR_TXE)) {
        spi->DR = TxBuf[0];
    }

    /* Enable TXEIE so the ISR feeds bytes 1..N-1 proactively on TXE events */
    SET_BIT(spi->CR2, SPI_CR2_TXEIE);

    Spi_ExitCritical(pm);
}

/* ================================================================== */
/*  Spi_StartSlaveReception                                            */
/* ================================================================== */
void Spi_StartSlaveReception(uint8 SpiId, Spi_FrameCallback_t Callback,
                              uint8 *RxBuf, uint8 Length) {
    Spi_RegMap_t *spi = SPI_GET_PERIPH(SpiId);

    Spi_SlaveCallback = Callback;
    Spi_SlaveRxBuf    = RxBuf;
    Spi_SlaveRxLen    = Length;
    Spi_SlaveRxIdx    = 0U;

    /* Enable RXNE interrupt — every received byte triggers the ISR */
    SET_BIT(spi->CR2, SPI_CR2_RXNEIE);

    uint8 irqNum = (SpiId == SPI_PERIPHERAL_1) ? SPI1_IRQ_NUM : SPI2_IRQ_NUM;
    Nvic_EnableIrq(irqNum);
}

/* ================================================================== */
/*  SPI1_IRQHandler                                                    */
/*                                                                     */
/*  Shared handler for both Master and Slave roles.                   */
/*  Spi_MasterActive distinguishes which context is active.           */
/*                                                                     */
/*  Master path : TXE → feed next TX byte; RXNE → collect RX byte.   */
/*                On frame done → disable interrupts → CS high →      */
/*                invoke user callback.                                */
/*                                                                     */
/*  Slave path  : RXNE → store byte → load next TX byte.             */
/*                On frame done → re-preload byte 0 → invoke callback */
/*                                                                     */
/*  OVR handling: Both paths clear overrun at the end to keep the     */
/*  peripheral healthy for subsequent transfers.                       */
/* ================================================================== */
void SPI1_IRQHandler(void) {
    Spi_RegMap_t *spi = (Spi_RegMap_t *)SPI1_BASE_ADDR;

    /* ---------------------------------------------------------------- */
    /*  MASTER path                                                      */
    /* ---------------------------------------------------------------- */
    if (Spi_MasterActive) {

        /* RXNE: collect the received byte */
        if (READ_BIT(spi->SR, SPI_SR_RXNE)) {
            uint8 received = (uint8)spi->DR;
            if (Spi_MasterRxIdx < Spi_MasterLen) {
                Spi_MasterRxBuf[Spi_MasterRxIdx] = received;
                Spi_MasterRxIdx++;
            }

            if (Spi_MasterRxIdx < Spi_MasterLen) {
                /* Feed the next TX byte. This naturally introduces an inter-byte delay
                   while the Master CPU processes the RXNE interrupt, giving the Slave
                   time to load its own DR for this next byte. */
                spi->DR = Spi_MasterTxBuf[Spi_MasterTxIdx];
                Spi_MasterTxIdx++;
            } else {
                /* Frame complete — disable RXNE interrupt, release CS */
                CLEAR_BIT(spi->CR2, SPI_CR2_RXNEIE);
                Spi_DeassertCs();
                Spi_MasterActive = 0U;

                if (Spi_MasterCallback != (void*)0) {
                    Spi_MasterCallback(Spi_MasterRxBuf, Spi_MasterLen);
                }
            }
        }

        /* Master path handled — skip Slave logic */
        goto spi_ovr_check;
    }

    /* ---------------------------------------------------------------- */
    /*  SLAVE path                                                       */
    /* ---------------------------------------------------------------- */

    /* TXE: proactively load the next byte to transmit BEFORE master clocks it */
    if (READ_BIT(spi->CR2, SPI_CR2_TXEIE) && READ_BIT(spi->SR, SPI_SR_TXE)) {
        if (Spi_SlaveTxBuf != (void*)0 && Spi_SlaveTxIdx < Spi_SlaveTxLen) {
            spi->DR = Spi_SlaveTxBuf[Spi_SlaveTxIdx];
            Spi_SlaveTxIdx++;
        }
        /* All TX bytes loaded — disable TXE interrupt to avoid spurious fires */
        if (Spi_SlaveTxIdx >= Spi_SlaveTxLen) {
            CLEAR_BIT(spi->CR2, SPI_CR2_TXEIE);
        }
    }

    /* RXNE: collect the received byte from master */
    if (READ_BIT(spi->SR, SPI_SR_RXNE)) {
        uint8 received = (uint8)spi->DR;

        if (Spi_SlaveRxBuf != (void*)0 && Spi_SlaveRxIdx < Spi_SlaveRxLen) {
            Spi_SlaveRxBuf[Spi_SlaveRxIdx] = received;
            Spi_SlaveRxIdx++;
        }

        if (Spi_SlaveRxIdx >= Spi_SlaveRxLen) {
            /* Frame complete — re-arm TX for the next exchange */
            Spi_SlaveRxIdx = 0U;
            Spi_SlaveTxIdx = 0U;

            if (Spi_SlaveTxBuf != (void*)0 && Spi_SlaveTxLen > 0U) {
                Spi_SlaveTxIdx = 1U;
                if (READ_BIT(spi->SR, SPI_SR_TXE)) {
                    spi->DR = Spi_SlaveTxBuf[0];
                }
                /* Re-enable TXEIE so remaining bytes are fed proactively */
                SET_BIT(spi->CR2, SPI_CR2_TXEIE);
            }

            if (Spi_SlaveCallback != (void*)0) {
                Spi_SlaveCallback((uint8 *)Spi_SlaveRxBuf, Spi_SlaveRxLen);
            }
        }
    }

    /* ---------------------------------------------------------------- */
spi_ovr_check:
    /* OVR (Overrun) clear sequence: read DR then SR */
    if (READ_BIT(spi->SR, SPI_SR_OVR)) {
        volatile uint8 tmp = (uint8)spi->DR;
        tmp = (uint8)spi->SR;
        (void)tmp;
    }
}

/**
 * Usart.c
 *
 *  Created on: Wed May 24 2023
 *  Author    : Abdullah Darwish
 *
 * USART1 driver using interrupt-driven RX and TX ring buffers.
 */

#include "stm32f401xe.h"
#include "Usart.h"
#include "Gpio.h"
#include "RingBuffer.h"
#include "Rcc.h"
#include "Nvic.h"
#include "Std_Types.h"

static RingBufferType usart1_rx_ring;
static RingBufferType usart1_tx_ring;

void Usart1_Init(void)
{
    Rcc_EnableClock(RCC_BUS_AHB1, RCC_AHB1_GPIOAEN_BIT);
    Rcc_EnableClock(RCC_BUS_APB2, RCC_APB2_USART1EN_BIT);

    RB_Init(&usart1_rx_ring);
    RB_Init(&usart1_tx_ring);

    Gpio_Init(GPIO_A, 9, GPIO_AF, GPIO_PUSH_PULL);
    Gpio_Init(GPIO_A, 10, GPIO_AF, GPIO_PUSH_PULL);

    Gpio_SetAF(GPIO_A, 9, GPIO_AF7);
    Gpio_SetAF(GPIO_A, 10, GPIO_AF7);

    USART1->CR1 = 0U;
    USART1->CR2 = 0U;
    USART1->CR3 = 0U;

    /* 8-bit word length, 1 stop bit, oversampling by 16. */
    USART1->CR1 &= ~(1UL << USART_CR1_M_Pos);
    USART1->CR2 &= ~(USART_CR2_STOP_Msk);
    USART1->CR1 &= ~(1UL << USART_CR1_OVER8_Pos);

    /* Baud Rate 9600 for the current project clock setup. */
    USART1->BRR = 0x683U;

    /* Enable transmitter, receiver, and RX interrupt. TXE interrupt is enabled only when data is queued. */
    USART1->CR1 |= USART_CR1_TE;
    USART1->CR1 |= USART_CR1_RE;
    USART1->CR1 |= USART_CR1_RXNEIE;
    USART1->CR1 &= ~USART_CR1_TXEIE;

    Nvic_EnableIrq(USART1_IRQn);

    /* Enable USART1. */
    USART1->CR1 |= USART_CR1_UE;
}

uint8 Usart1_TransmitByte(uint8 Byte)
{
    if (RB_Enqueue(&usart1_tx_ring, Byte) == FALSE)
    {
        return Tx_NOK;
    }

    /* Start/continue interrupt-driven transmission. */
    USART1->CR1 |= USART_CR1_TXEIE;

    return Tx_OK;
}

// void Usart1_TransmitString(const char *Str)
// {
//     uint32 i = 0U;

//     if (Str == (const char*)0)
//     {
//         return;
//     }

//     while (Str[i] != '\0')
//     {
//         if (Usart1_TransmitByte((uint8)Str[i]) == Tx_NOK)
//         {
//             break;
//         }

//         i++;
//     }
// }


void Usart1_TransmitString(const char *Str)
{
    uint32 i = 0U;
    uint32 len = 0U;
    uint32 free_space;

    if (Str == (const char*)0)
    {
        return;
    }

    while (Str[len] != '\0')
    {
        len++;
    }

    if (len == 0U)
    {
        return;
    }

    /*
     * Do not send partial strings.
     * If the TX ring does not have enough space for the whole message,
     * skip this message completely.
     */
    free_space = RB_SIZE - RB_Available(&usart1_tx_ring);

    if (free_space < len)
    {
        return;
    }

    while (Str[i] != '\0')
    {
        (void)RB_Enqueue(&usart1_tx_ring, (uint8)Str[i]);
        i++;
    }

    USART1->CR1 |= USART_CR1_TXEIE;
}





uint8 Usart1_ReceiveByte(void)
{
    while ((USART1->SR & USART_SR_RXNE_Msk) == 0U)
    {
        /* Blocking receive is kept only for manual/debug polling. */
    }

    return (uint8)USART1->DR;
}

uint8 Usart1_GetByte(uint8 *data)
{
    return RB_Dequeue(&usart1_rx_ring, data);
}

char* Usart1_ReadLine(char *buffer, uint32 maxLen)
{
    static uint32 idx = 0U;
    uint8 ch;

    if ((buffer == (char*)0) || (maxLen == 0U))
    {
        return (char*)0;
    }

    while (RB_Available(&usart1_rx_ring) > 0U)
    {
        ch = RB_Peek(&usart1_rx_ring);

        if ((ch == (uint8)'\n') || (ch == (uint8)'\r'))
        {
            (void)RB_Dequeue(&usart1_rx_ring, &ch);

            /* Consume paired CR/LF if it is already available. */
            if (RB_Available(&usart1_rx_ring) > 0U)
            {
                uint8 next = RB_Peek(&usart1_rx_ring);

                if (((ch == (uint8)'\r') && (next == (uint8)'\n')) ||
                    ((ch == (uint8)'\n') && (next == (uint8)'\r')))
                {
                    (void)RB_Dequeue(&usart1_rx_ring, &next);
                }
            }

            buffer[idx] = '\0';
            idx = 0U;
            return buffer;
        }

        (void)RB_Dequeue(&usart1_rx_ring, &ch);

        if (idx < (maxLen - 1U))
        {
            buffer[idx] = (char)ch;
            idx++;
        }
        else
        {
            /* Line is too long for caller buffer. Drop current partial line safely. */
            idx = 0U;
            buffer[0] = '\0';
            return (char*)0;
        }
    }

    return (char*)0;
}

void USART1_IRQHandler(void)
{
    uint32 sr = USART1->SR;
    uint8 byte;

    /*
     * Clear USART error conditions.
     * On STM32F4, reading SR followed by DR clears ORE/FE/NE/PE.
     */
    if ((sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) != 0U)
    {
        volatile uint32 dummy;
        dummy = USART1->DR;
        (void)dummy;
    }
    else if ((sr & USART_SR_RXNE) != 0U)
    {
        byte = (uint8)USART1->DR;
        (void)RB_EnqueueFromISR(&usart1_rx_ring, byte);
    }

    /* TX interrupt: transmit next queued byte, or disable TXE interrupt when empty. */
    if (((USART1->CR1 & USART_CR1_TXEIE) != 0U) &&
        ((sr & USART_SR_TXE) != 0U))
    {
        if (RB_DequeueFromISR(&usart1_tx_ring, &byte) == TRUE)
        {
            USART1->DR = byte;
        }
        else
        {
            USART1->CR1 &= ~USART_CR1_TXEIE;
        }
    }
}

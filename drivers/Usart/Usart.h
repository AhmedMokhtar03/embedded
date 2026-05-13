/**
 * Usart.h
 *
 *  Created on: Wed May 24 2023
 *  Author    : Abdullah Darwish
 *
 * USART1 driver using interrupt-driven RX and TX ring buffers.
 */

#ifndef USART_H
#define USART_H

#include "Std_Types.h"

#define Tx_OK    0U
#define Tx_NOK   1U

void Usart1_Init(void);

/* Non-blocking transmit: queues one byte into the TX ring buffer. */
uint8 Usart1_TransmitByte(uint8 Byte);

/* Blocking receive: keep for manual/debug use only, not for FSM logic. */
uint8 Usart1_ReceiveByte(void);

/* Non-blocking transmit: queues as much of the string as fits in TX buffer. */
void Usart1_TransmitString(const char* Str);

/*
 * Non-blocking read of a single byte.
 * Returns 0 if no data, else 1 and the byte in *data.
 */
uint8 Usart1_GetByte(uint8 *data);

/*
 * Extracts a complete line terminated by '\n' or '\r' from the RX ring buffer.
 * The line is stored in 'buffer' with a null terminator.
 * Returns buffer if a full line is available, otherwise returns 0.
 */
char* Usart1_ReadLine(char *buffer, uint32 maxLen);

#endif /* USART_H */
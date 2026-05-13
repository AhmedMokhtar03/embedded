/**
 * RingBuffer.h
 *
 * Created on: 2026-04-25
 * Author    : AbdallahDarwish
 *
 * Fixed for interrupt-safe USART usage.
 */

#ifndef RINGBUFFER_H
#define RINGBUFFER_H

#include "Std_Types.h"

#define RB_SIZE 256U   /* should be a power of two for fast modulo */

typedef struct
{
    uint8 buffer[RB_SIZE];
    volatile uint32 writeIndex;
    volatile uint32 readIndex;
    volatile uint32 count;
} RingBufferType;

void RB_Init(RingBufferType* rb);

/* Main-context APIs: protected with Enter_Critical()/Exit_Critical(). */
boolean RB_Enqueue(RingBufferType* rb, uint8 byte);        /* returns FALSE if full */
boolean RB_Dequeue(RingBufferType* rb, uint8* byte);       /* returns FALSE if empty */
uint8 RB_Peek(const RingBufferType* rb);                   /* returns 0 if empty */
boolean RB_IsEmpty(const RingBufferType* rb);
boolean RB_IsFull(const RingBufferType* rb);
uint32 RB_Available(const RingBufferType* rb);
void RB_Flush(RingBufferType* rb);

/* ISR-context APIs: do not call Enter_Critical()/Exit_Critical() from inside ISR. */
boolean RB_EnqueueFromISR(RingBufferType* rb, uint8 byte); /* returns FALSE if full */
boolean RB_DequeueFromISR(RingBufferType* rb, uint8* byte);/* returns FALSE if empty */

#endif /* RINGBUFFER_H */

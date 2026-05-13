/**
 * RingBuffer.c
 *
 * Created on: 2026-04-25
 * Author    : AbdallahDarwish
 *
 * Interrupt-safe circular byte buffer implementation.
 */

#include "RingBuffer.h"
#include "SystemControl.h"

void RB_Init(RingBufferType* rb)
{
    if (rb == (RingBufferType*)0)
    {
        return;
    }

    Enter_Critical();

    rb->writeIndex = 0U;
    rb->readIndex = 0U;
    rb->count = 0U;

    Exit_Critical();
}

boolean RB_Enqueue(RingBufferType* rb, uint8 byte)
{
    boolean result = FALSE;

    if (rb == (RingBufferType*)0)
    {
        return FALSE;
    }

    Enter_Critical();

    if (rb->count < RB_SIZE)
    {
        rb->buffer[rb->writeIndex] = byte;
        rb->writeIndex = (rb->writeIndex + 1U) % RB_SIZE;
        rb->count++;
        result = TRUE;
    }

    Exit_Critical();

    return result;
}

boolean RB_Dequeue(RingBufferType* rb, uint8* byte)
{
    boolean result = FALSE;

    if ((rb == (RingBufferType*)0) || (byte == (uint8*)0))
    {
        return FALSE;
    }

    Enter_Critical();

    if (rb->count > 0U)
    {
        *byte = rb->buffer[rb->readIndex];
        rb->readIndex = (rb->readIndex + 1U) % RB_SIZE;
        rb->count--;
        result = TRUE;
    }

    Exit_Critical();

    return result;
}

uint8 RB_Peek(const RingBufferType* rb)
{
    uint8 byte = 0U;

    if (rb == (const RingBufferType*)0)
    {
        return 0U;
    }

    Enter_Critical();

    if (rb->count > 0U)
    {
        byte = rb->buffer[rb->readIndex];
    }

    Exit_Critical();

    return byte;
}

boolean RB_IsEmpty(const RingBufferType* rb)
{
    return (RB_Available(rb) == 0U) ? TRUE : FALSE;
}

boolean RB_IsFull(const RingBufferType* rb)
{
    return (RB_Available(rb) >= RB_SIZE) ? TRUE : FALSE;
}

uint32 RB_Available(const RingBufferType* rb)
{
    uint32 available = 0U;

    if (rb == (const RingBufferType*)0)
    {
        return 0U;
    }

    Enter_Critical();
    available = rb->count;
    Exit_Critical();

    return available;
}

void RB_Flush(RingBufferType* rb)
{
    if (rb == (RingBufferType*)0)
    {
        return;
    }

    Enter_Critical();

    rb->writeIndex = 0U;
    rb->readIndex = 0U;
    rb->count = 0U;

    Exit_Critical();
}

boolean RB_EnqueueFromISR(RingBufferType* rb, uint8 byte)
{
    if (rb == (RingBufferType*)0)
    {
        return FALSE;
    }

    if (rb->count >= RB_SIZE)
    {
        return FALSE;
    }

    rb->buffer[rb->writeIndex] = byte;
    rb->writeIndex = (rb->writeIndex + 1U) % RB_SIZE;
    rb->count++;

    return TRUE;
}

boolean RB_DequeueFromISR(RingBufferType* rb, uint8* byte)
{
    if ((rb == (RingBufferType*)0) || (byte == (uint8*)0))
    {
        return FALSE;
    }

    if (rb->count == 0U)
    {
        return FALSE;
    }

    *byte = rb->buffer[rb->readIndex];
    rb->readIndex = (rb->readIndex + 1U) % RB_SIZE;
    rb->count--;

    return TRUE;
}

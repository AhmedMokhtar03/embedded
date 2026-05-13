/**
 * Rcc.c
 */

#include "Rcc.h"
#include "Bit_Math.h"

#define RCC_AHB1ENR (*(volatile uint32 *)0x40023830UL)
#define RCC_AHB2ENR (*(volatile uint32 *)0x40023834UL)
#define RCC_APB1ENR (*(volatile uint32 *)0x40023840UL)
#define RCC_APB2ENR (*(volatile uint32 *)0x40023844UL)

static volatile uint32* Rcc_GetBusEnReg(uint8 BusId)
{
    switch (BusId)
    {
        case RCC_BUS_AHB1:
            return &RCC_AHB1ENR;
        case RCC_BUS_AHB2:
            return &RCC_AHB2ENR;
        case RCC_BUS_APB1:
            return &RCC_APB1ENR;
        case RCC_BUS_APB2:
            return &RCC_APB2ENR;
        default:
            return (volatile uint32 *)0;
    }
}

void Rcc_EnableClock(uint8 BusId, uint8 PeripheralBit)
{
    volatile uint32* reg = Rcc_GetBusEnReg(BusId);

    if ((reg != (volatile uint32 *)0) && (PeripheralBit < 32U))
    {
        SET_BIT((*reg), PeripheralBit);
        (void)(*reg);
    }
}

void Rcc_DisableClock(uint8 BusId, uint8 PeripheralBit)
{
    volatile uint32* reg = Rcc_GetBusEnReg(BusId);

    if ((reg != (volatile uint32 *)0) && (PeripheralBit < 32U))
    {
        CLEAR_BIT((*reg), PeripheralBit);
    }
}

uint8 Rcc_IsClockEnabled(uint8 BusId, uint8 PeripheralBit)
{
    volatile uint32* reg = Rcc_GetBusEnReg(BusId);

    if ((reg != (volatile uint32 *)0) && (PeripheralBit < 32U))
    {
        return (uint8)READ_BIT((*reg), PeripheralBit);
    }

    return 0U;
}
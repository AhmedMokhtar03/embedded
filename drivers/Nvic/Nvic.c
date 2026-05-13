/**
 * Nvic.c
 *
 * Created on: 2026-04-12
 * Author    : AbdallahDarwish
 */

#include "Nvic.h"

typedef struct {
    volatile uint32 NVIC_ISER[8];
    uint32 _r[24];
    volatile uint32 NVIC_ICER[8];
    uint32 _r2[24];
    volatile uint32 NVIC_ISPR[8];
    uint32 _r3[24];
    volatile uint32 NVIC_ICPR[8];
} NvicType;

#define NVIC          ((NvicType*)0xE000E100)
#define NVIC_IPR      ((volatile uint8*)0xE000E400)
#define SCB_AIRCR     (*(volatile uint32*)0xE000ED0C)


void Nvic_EnableIrq(uint8 IrqNumber) {
    NVIC->NVIC_ISER[IrqNumber / 32] |= (0x01 << (IrqNumber % 32));
}


void Nvic_DisableIrq(uint8 IrqNumber) {
    NVIC->NVIC_ICER[IrqNumber / 32] |= (0x01 << (IrqNumber % 32));
}

void Nvic_SetPriority(uint8 IrqNumber, uint8 Priority) {
    NVIC_IPR[IrqNumber] = (uint8)(Priority << 4);
}

void Nvic_SetPendingIrq(uint8 IrqNumber) {
    NVIC->NVIC_ISPR[IrqNumber / 32] |= (0x01 << (IrqNumber % 32));
}

void Nvic_ClearPendingIrq(uint8 IrqNumber) {
    NVIC->NVIC_ICPR[IrqNumber / 32] |= (0x01 << (IrqNumber % 32));
}

void Nvic_SetPriorityGrouping(uint8 PriorityGrouping) {
    SCB_AIRCR = (0x5FAUL << 16) | ((uint32)(PriorityGrouping & 0x07U) << 8);
}

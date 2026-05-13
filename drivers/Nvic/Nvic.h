/**
 * Nvic.h
 *
 * Created on: 2026-04-12
 * Author    : AbdallahDarwish
 */

#ifndef NVIC_H
#define NVIC_H
#include "Std_Types.h"


void Nvic_EnableIrq(uint8 IrqNumber);


void Nvic_DisableIrq(uint8 IrqNumber);

void Nvic_SetPriority(uint8 IrqNumber, uint8 Priority);

void Nvic_SetPendingIrq(uint8 IrqNumber);

void Nvic_ClearPendingIrq(uint8 IrqNumber);

void Nvic_SetPriorityGrouping(uint8 PriorityGrouping);


#endif //NVIC_H

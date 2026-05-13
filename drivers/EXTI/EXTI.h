/**
 * EXTI.h
 *
 *  Created on: 4/23/2025
 *  Author    : AbdullahDarwish
 *
 *  External Interrupt (EXTI) Controller
 */

#ifndef EXTI_H
#define EXTI_H

#include "Std_Types.h"

typedef void (*ExtiCallback)(void);

/* ========== EXTI Base Address ========== */
#define EXTI_BASE_ADDR          0x40013C00
#define SYSCFG_BASE_ADDR        0x40013800

/* ========== EXTI Registers ========== */
#define EXTI_IMR                (*(volatile uint32*)(EXTI_BASE_ADDR + 0x00))
#define EXTI_EMR                (*(volatile uint32*)(EXTI_BASE_ADDR + 0x04))
#define EXTI_RTSR               (*(volatile uint32*)(EXTI_BASE_ADDR + 0x08))
#define EXTI_FTSR               (*(volatile uint32*)(EXTI_BASE_ADDR + 0x0C))
#define EXTI_SWIER              (*(volatile uint32*)(EXTI_BASE_ADDR + 0x10))
#define EXTI_PR                 (*(volatile uint32*)(EXTI_BASE_ADDR + 0x14))

/* ========== SYSCFG Registers ========== */
#define SYSCFG_MEMRMP           (*(volatile uint32*)(SYSCFG_BASE_ADDR + 0x00))
#define SYSCFG_PMC              (*(volatile uint32*)(SYSCFG_BASE_ADDR + 0x04))
#define SYSCFG_EXTICR1          (*(volatile uint32*)(SYSCFG_BASE_ADDR + 0x08))
#define SYSCFG_EXTICR2          (*(volatile uint32*)(SYSCFG_BASE_ADDR + 0x0C))
#define SYSCFG_EXTICR3          (*(volatile uint32*)(SYSCFG_BASE_ADDR + 0x10))
#define SYSCFG_EXTICR4          (*(volatile uint32*)(SYSCFG_BASE_ADDR + 0x14))

/* ========== EXTI Pin Definitions ========== */
#define EXTI_PIN_EMERGENCY_RESET    0   /* Pin for emergency reset button */
#define EXTI_PIN_DOORBELL           1   /* Pin for doorbell button */

/* ========== EXTI Port Selection ========== */
#define EXTI_PORT_A             0
#define EXTI_PORT_B             1
#define EXTI_PORT_C             2
#define EXTI_PORT_D             3

/* ========== Edge Configuration ========== */
#define EXTI_RISING_EDGE        0
#define EXTI_FALLING_EDGE       1
#define EXTI_BOTH_EDGES         2

/**
 * Initialize EXTI for a specific pin
 * @param pin: Pin number (0-15)
 * @param port: Port (A=0, B=1, C=2, D=3)
 * @param edge: Edge trigger type (EXTI_RISING_EDGE, EXTI_FALLING_EDGE, EXTI_BOTH_EDGES)
 */
void EXTI_Init(uint8 pin, uint8 port, uint8 edge);

/**
 * Enable EXTI interrupt for a pin
 * @param pin: Pin number (0-15)
 */
void EXTI_EnableInterrupt(uint8 pin);

/**
 * Disable EXTI interrupt for a pin
 * @param pin: Pin number (0-15)
 */
void EXTI_DisableInterrupt(uint8 pin);

/**
 * Clear pending flag for a pin
 * @param pin: Pin number (0-15)
 */
void EXTI_ClearPendingFlag(uint8 pin);

/**
 * Check if pending flag is set
 * @param pin: Pin number (0-15)
 */
uint8 EXTI_GetPendingFlag(uint8 pin);

void EXTI_SetCallback(uint8 pin, ExtiCallback callback);

#endif //EXTI_H

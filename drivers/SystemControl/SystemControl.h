/**
 * SystemControl.h
 *
 * Critical Section Management and System Control
 * Provides Enter_Critical/Exit_Critical mechanisms to protect
 * shared resources between ISRs and main FSM
 *
 */

#ifndef SYSTEM_CONTROL_H
#define SYSTEM_CONTROL_H

#include "Std_Types.h"

/* ========== Critical Section Macros ========== */
/**
 * Enter Critical Section - Disables all interrupts
 * Must be paired with Exit_Critical()
 */
#define Enter_Critical()        SystemControl_EnterCritical()

/**
 * Exit Critical Section - Re-enables interrupts
 * Must follow Enter_Critical()
 */
#define Exit_Critical()         SystemControl_ExitCritical()

/* ========== System Control Functions ========== */

/**
 * Initialize System Control
 * Sets up PRIMASK for critical section management
 */
void SystemControl_Init(void);

/**
 * Enter Critical Section - Disable interrupts
 * Saves current interrupt state for nested protection
 */
void SystemControl_EnterCritical(void);

/**
 * Exit Critical Section - Restore interrupt state
 * Safely re-enables interrupts if not nested
 */
void SystemControl_ExitCritical(void);

/**
 * Get current interrupt enable state
 * @return 0 if interrupts disabled, 1 if enabled
 */
uint8 SystemControl_GetInterruptState(void);

/**
 * Disable all interrupts immediately
 */
void SystemControl_DisableInterrupts(void);

/**
 * Enable all interrupts immediately
 */
void SystemControl_EnableInterrupts(void);

#endif /* SYSTEM_CONTROL_H */

/**
 * SystemControl.c
 *
 * Critical Section Management Implementation
 * Manages interrupt masking for protecting shared resources
 */

#include "SystemControl.h"

/* Static variable to track critical section nesting level */
static uint8 CriticalNestLevel = 0U;

/* Static variable to save the previous PRIMASK state */
static uint8 PrevPrimaskState = 0U;

/**
 * Inline assembly function to read PRIMASK
 * PRIMASK[0] = 1 means interrupts are masked (disabled)
 * PRIMASK[0] = 0 means interrupts are enabled
 */
static inline uint8 __GetPrimask(void) {
    uint32 result;
    __asm volatile ("MRS %0, primask" : "=r" (result));
    return (uint8)(result & 0x01U);
}

/**
 * Inline assembly function to set PRIMASK
 */
static inline void __SetPrimask(uint32 primask) {
    __asm volatile ("MSR primask, %0" : : "r" (primask));
}

/**
 * Initialize System Control
 */
void SystemControl_Init(void) {
    CriticalNestLevel = 0U;
    PrevPrimaskState = 0U;
}

/**
 * Enter Critical Section
 * Supports nested critical sections
 */
void SystemControl_EnterCritical(void) {
    /* Read current PRIMASK state only at first level */
    if (CriticalNestLevel == 0U) {
        PrevPrimaskState = __GetPrimask();
    }
    
    /* Disable interrupts */
    __asm volatile ("CPSID I");
    
    /* Increment nesting level */
    CriticalNestLevel++;
}

/**
 * Exit Critical Section
 * Safely handles nested critical sections
 */
void SystemControl_ExitCritical(void) {
    /* Check for nesting mismatch */
    if (CriticalNestLevel > 0U) {
        CriticalNestLevel--;
        
        /* Only restore state when exiting outermost level */
        if (CriticalNestLevel == 0U) {
            if (PrevPrimaskState == 0U) {
                /* Re-enable interrupts */
                __asm volatile ("CPSIE I");
            }
            /* If PrevPrimaskState == 1, interrupts stay disabled */
        }
    }
}

/**
 * Get current interrupt enable state
 * @return 1 if interrupts enabled, 0 if disabled
 */
uint8 SystemControl_GetInterruptState(void) {
    uint32 primask = __GetPrimask();
    return (uint8)((primask & 0x01U) == 0U ? 1U : 0U);
}

/**
 * Disable all interrupts immediately
 */
void SystemControl_DisableInterrupts(void) {
    __asm volatile ("CPSID I");
}

/**
 * Enable all interrupts immediately
 */
void SystemControl_EnableInterrupts(void) {
    __asm volatile ("CPSIE I");
}

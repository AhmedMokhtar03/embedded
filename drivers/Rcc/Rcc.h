/**
 * Rcc.h
 */

#ifndef RCC_H
#define RCC_H

#include "Std_Types.h"

/* Bus IDs */
#define RCC_BUS_AHB1 0U
#define RCC_BUS_AHB2 1U
#define RCC_BUS_APB1 2U
#define RCC_BUS_APB2 3U

/* Common peripheral enable bit positions */
#define RCC_AHB1_GPIOAEN_BIT 0U
#define RCC_AHB1_GPIOBEN_BIT 1U
#define RCC_AHB1_GPIOCEN_BIT 2U
#define RCC_AHB1_GPIODEN_BIT 3U

#define RCC_APB1_TIM4EN_BIT 2U
#define RCC_APB1_TIM3EN_BIT 1U
/* TIM2 enable bit (APB1ENR bit 0) */
#define RCC_APB1_TIM2EN_BIT 0U
/* TIM5 enable bit (APB1ENR bit 3) */
#define RCC_APB1_TIM5EN_BIT 3U

#define RCC_APB2_ADC1EN_BIT 8U
#define RCC_APB2_USART1EN_BIT 4U
#define RCC_APB2_SPI1EN_BIT 12U
#define RCC_APB2_SYSCFGEN_BIT 14U

void Rcc_EnableClock(uint8 BusId, uint8 PeripheralBit);
void Rcc_DisableClock(uint8 BusId, uint8 PeripheralBit);
uint8 Rcc_IsClockEnabled(uint8 BusId, uint8 PeripheralBit);

#endif /* RCC_H */
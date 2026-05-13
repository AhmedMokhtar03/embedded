/**
 * board_config.h
 * Hardware pin mappings and project timing for the dual-elevator system.
 * BOARD_IS_MASTER is supplied by CMake for master/slave builds.
 * If not supplied, it defaults to Master.
 */
#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

#include "Std_Types.h"
#include "Gpio.h"
#include "Spi.h"
#include "Timer.h"
#include "Pwm.h"

#ifndef BOARD_IS_MASTER
#define BOARD_IS_MASTER         1U
#endif

#define SCHEDULER_TICK_MS       1U
#define FSM_UPDATE_PERIOD_MS    1U
#define INPUT_DEBOUNCE_MS       50U
#define SPI_EXCHANGE_PERIOD_MS  50U
#define ALLOCATION_PERIOD_MS    50U
#define TELEMETRY_PERIOD_MS     500U
#define SPI_TIMEOUT_MS          100U

#define PORTA   GPIO_A
#define PORTB   GPIO_B
#define PORTC   GPIO_C
#define PORTD   GPIO_D
#define PIN0    0U
#define PIN1    1U
#define PIN2    2U
#define PIN3    3U
#define PIN4    4U
#define PIN5    5U
#define PIN6    6U
#define PIN7    7U
#define PIN8    8U
#define PIN9    9U
#define PIN10   10U
#define PIN11   11U
#define PIN12   12U
#define PIN13   13U
#define PIN14   14U
#define PIN15   15U

#define EXTI_PORT_FROM_GPIO(port) ((uint8)((port) - GPIO_A))

#define USART1_TX_PORT          GPIO_A
#define USART1_TX_PIN           9U
#define USART1_RX_PORT          GPIO_A
#define USART1_RX_PIN           10U

#define SPI_PERIPH_ID           SPI_PERIPHERAL_1
#define SPI_CS_PORT             GPIO_A
#define SPI_CS_PIN              4U
#define SPI_SCK_PORT            GPIO_A
#define SPI_SCK_PIN             5U
#define SPI_MISO_PORT           GPIO_A
#define SPI_MISO_PIN            6U
#define SPI_MOSI_PORT           GPIO_A
#define SPI_MOSI_PIN            7U
#define SPI_GPIO_AF             GPIO_AF5
#define SPI_BAUD_RATE_DIV       SPI_BAUD_DIV_16

#define MOTOR_PWM_PORT          GPIO_B
#define MOTOR_PWM_PIN           6U
#define MOTOR_PWM_AF            GPIO_AF2
#define MOTOR_PWM_TIMER         TIMER4
#define MOTOR_PWM_CHANNEL       PWM_CHANNEL_1
#define MOTOR_PWM_PSC           15U
#define MOTOR_PWM_ARR           99U

#define BTN_CABIN_PORT          GPIO_C
#define BTN_CABIN_F1_PIN        0U
#define BTN_CABIN_F2_PIN        1U
#define BTN_CABIN_F3_PIN        2U
#define BTN_CABIN_F4_PIN        3U
#define BTN_EMERGENCY_PORT      GPIO_C
#define BTN_EMERGENCY_PIN       4U

#define BTN_HALL_PORT           GPIO_B
#define BTN_HALL_U1_PIN         5U
#define BTN_HALL_D2_PIN         7U
#define BTN_HALL_U2_PIN         8U
#define BTN_HALL_D3_PIN         10U
#define BTN_HALL_U3_PIN         12U
#define BTN_HALL_D4_PIN         13U

#define SENSOR_FLOOR_1_PORT     GPIO_D
#define SENSOR_FLOOR_1_PIN      6U
#define SENSOR_FLOOR_2_PORT     GPIO_D
#define SENSOR_FLOOR_2_PIN      9U
#define SENSOR_FLOOR_3_PORT     GPIO_B
#define SENSOR_FLOOR_3_PIN      14U
#define SENSOR_FLOOR_4_PORT     GPIO_B
#define SENSOR_FLOOR_4_PIN      15U

#define IRQ_EXTI0               6U
#define IRQ_EXTI1               7U
#define IRQ_EXTI2               8U
#define IRQ_EXTI3               9U
#define IRQ_EXTI4               10U
#define IRQ_EXTI9_5             23U
#define IRQ_EXTI15_10           40U
#define IRQ_TIM2                28U
#define IRQ_TIM4                30U
#define IRQ_SPI1                35U
#define IRQ_USART1              37U

#endif /* BOARD_CONFIG_H */

#include "button_handlers.h"
#include "board_config.h"
#include "Gpio.h"
#include "EXTI.h"
#include "Nvic.h"
#include "request_queue.h"

extern volatile uint32 system_tick;

static ElevatorControl_t *ButtonCtrl = NULL;
static volatile uint32 last_cabin_press_time[4] = {0U, 0U, 0U, 0U};
static volatile uint32 last_hall_press_time[6] = {0U, 0U, 0U, 0U, 0U, 0U};
static volatile uint32 last_floor_sensor_time[4] = {0U, 0U, 0U, 0U};
static volatile uint32 last_emergency_time = 0U;

static uint8 Button_IsActiveLow(uint8 port, uint8 pin)
{
    return (Gpio_ReadPin(port, pin) == LOW) ? TRUE : FALSE;
}

static void Button_ConfigExtiInput(uint8 port, uint8 pin, uint8 edge, ExtiCallback callback)
{
    Gpio_Init(port, pin, GPIO_INPUT, GPIO_PULL_UP);
    EXTI_Init(pin, EXTI_PORT_FROM_GPIO(port), edge);
    EXTI_SetCallback(pin, callback);
    EXTI_EnableInterrupt(pin);
}

void ButtonHandlers_SetControlContext(ElevatorControl_t *ctrl)
{
    ButtonCtrl = ctrl;
}

void ButtonHandlers_ProcessCabinExti(uint8 floor)
{
    uint8 idx;
    uint8 local_elevator;
    const uint8 pins[4] = { BTN_CABIN_F1_PIN, BTN_CABIN_F2_PIN, BTN_CABIN_F3_PIN, BTN_CABIN_F4_PIN };

    if ((ButtonCtrl == NULL) || (floor < 1U) || (floor > 4U)) { return; }
    idx = (uint8)(floor - 1U);
    if (Button_IsActiveLow(BTN_CABIN_PORT, pins[idx]) == FALSE) { return; }
    if ((system_tick - last_cabin_press_time[idx]) < INPUT_DEBOUNCE_MS) { return; }

    last_cabin_press_time[idx] = system_tick;
    ButtonCtrl->button_press_count++;
    local_elevator = (BOARD_IS_MASTER != 0U) ? ELEVATOR_A : ELEVATOR_B;
    (void)ElevatorControl_AddInternalRequest(ButtonCtrl, local_elevator, floor);
}

void ButtonHandlers_ProcessHallwayExti(uint8 hall_index)
{
#if BOARD_IS_MASTER
    static const uint8 hall_pins[6] = { BTN_HALL_U1_PIN, BTN_HALL_D2_PIN, BTN_HALL_U2_PIN, BTN_HALL_D3_PIN, BTN_HALL_U3_PIN, BTN_HALL_D4_PIN };
    static const uint8 hall_floor[6] = { 1U, 2U, 2U, 3U, 3U, 4U };
    static const uint8 hall_dir[6] = { REQUEST_DIR_UP, REQUEST_DIR_DOWN, REQUEST_DIR_UP, REQUEST_DIR_DOWN, REQUEST_DIR_UP, REQUEST_DIR_DOWN };

    if ((ButtonCtrl == NULL) || (hall_index >= 6U)) { return; }
    if (Button_IsActiveLow(BTN_HALL_PORT, hall_pins[hall_index]) == FALSE) { return; }
    if ((system_tick - last_hall_press_time[hall_index]) < INPUT_DEBOUNCE_MS) { return; }

    last_hall_press_time[hall_index] = system_tick;
    ButtonCtrl->button_press_count++;
    (void)ElevatorControl_AddExternalRequest(ButtonCtrl, hall_floor[hall_index], hall_dir[hall_index]);
#else
    (void)hall_index;
#endif
}

void ButtonHandlers_ProcessFloorSensorExti(uint8 floor)
{
    uint8 idx;
    uint8 local_elevator;
    const uint8 ports[4] = { SENSOR_FLOOR_1_PORT, SENSOR_FLOOR_2_PORT, SENSOR_FLOOR_3_PORT, SENSOR_FLOOR_4_PORT };
    const uint8 pins[4] = { SENSOR_FLOOR_1_PIN, SENSOR_FLOOR_2_PIN, SENSOR_FLOOR_3_PIN, SENSOR_FLOOR_4_PIN };

    if ((ButtonCtrl == NULL) || (floor < 1U) || (floor > 4U)) { return; }
    idx = (uint8)(floor - 1U);
    if (Button_IsActiveLow(ports[idx], pins[idx]) == FALSE) { return; }
    if ((system_tick - last_floor_sensor_time[idx]) < INPUT_DEBOUNCE_MS) { return; }

    last_floor_sensor_time[idx] = system_tick;
    local_elevator = (BOARD_IS_MASTER != 0U) ? ELEVATOR_A : ELEVATOR_B;
    ElevatorControl_UpdateFloorSensor(ButtonCtrl, local_elevator, floor);
}

void ButtonHandlers_ProcessEmergencyExti(void)
{
    if (ButtonCtrl == NULL) { return; }
    if (Button_IsActiveLow(BTN_EMERGENCY_PORT, BTN_EMERGENCY_PIN) == FALSE) { return; }
    if ((system_tick - last_emergency_time) < INPUT_DEBOUNCE_MS) { return; }

    last_emergency_time = system_tick;

    /* Emergency button is a latched toggle: first press stops, next press resets to IDLE. */
    if (ButtonCtrl->emergency_stop_active == TRUE) {
        ElevatorControl_ClearEmergency(ButtonCtrl);
    } else {
        ElevatorControl_EmergencyStop(ButtonCtrl);
    }
}

static void CabinF1_Callback(void) { ButtonHandlers_ProcessCabinExti(1U); }
static void CabinF2_Callback(void) { ButtonHandlers_ProcessCabinExti(2U); }
static void CabinF3_Callback(void) { ButtonHandlers_ProcessCabinExti(3U); }
static void CabinF4_Callback(void) { ButtonHandlers_ProcessCabinExti(4U); }
static void Emergency_Callback(void) { ButtonHandlers_ProcessEmergencyExti(); }
#if BOARD_IS_MASTER
static void HallU1_Callback(void) { ButtonHandlers_ProcessHallwayExti(0U); }
static void HallD2_Callback(void) { ButtonHandlers_ProcessHallwayExti(1U); }
static void HallU2_Callback(void) { ButtonHandlers_ProcessHallwayExti(2U); }
static void HallD3_Callback(void) { ButtonHandlers_ProcessHallwayExti(3U); }
static void HallU3_Callback(void) { ButtonHandlers_ProcessHallwayExti(4U); }
static void HallD4_Callback(void) { ButtonHandlers_ProcessHallwayExti(5U); }
#endif
static void Floor1_Callback(void) { ButtonHandlers_ProcessFloorSensorExti(1U); }
static void Floor2_Callback(void) { ButtonHandlers_ProcessFloorSensorExti(2U); }
static void Floor3_Callback(void) { ButtonHandlers_ProcessFloorSensorExti(3U); }
static void Floor4_Callback(void) { ButtonHandlers_ProcessFloorSensorExti(4U); }

void ButtonHandlers_Init(void)
{
    Nvic_SetPriority(IRQ_EXTI4, 0U);
    Nvic_SetPriority(IRQ_EXTI0, 2U);
    Nvic_SetPriority(IRQ_EXTI1, 2U);
    Nvic_SetPriority(IRQ_EXTI2, 2U);
    Nvic_SetPriority(IRQ_EXTI3, 2U);
    Nvic_SetPriority(IRQ_EXTI9_5, 2U);
    Nvic_SetPriority(IRQ_EXTI15_10, 2U);

    Button_ConfigExtiInput(BTN_CABIN_PORT, BTN_CABIN_F1_PIN, EXTI_FALLING_EDGE, CabinF1_Callback);
    Button_ConfigExtiInput(BTN_CABIN_PORT, BTN_CABIN_F2_PIN, EXTI_FALLING_EDGE, CabinF2_Callback);
    Button_ConfigExtiInput(BTN_CABIN_PORT, BTN_CABIN_F3_PIN, EXTI_FALLING_EDGE, CabinF3_Callback);
    Button_ConfigExtiInput(BTN_CABIN_PORT, BTN_CABIN_F4_PIN, EXTI_FALLING_EDGE, CabinF4_Callback);
    Button_ConfigExtiInput(BTN_EMERGENCY_PORT, BTN_EMERGENCY_PIN, EXTI_FALLING_EDGE, Emergency_Callback);

#if BOARD_IS_MASTER
    Button_ConfigExtiInput(BTN_HALL_PORT, BTN_HALL_U1_PIN, EXTI_FALLING_EDGE, HallU1_Callback);
    Button_ConfigExtiInput(BTN_HALL_PORT, BTN_HALL_D2_PIN, EXTI_FALLING_EDGE, HallD2_Callback);
    Button_ConfigExtiInput(BTN_HALL_PORT, BTN_HALL_U2_PIN, EXTI_FALLING_EDGE, HallU2_Callback);
    Button_ConfigExtiInput(BTN_HALL_PORT, BTN_HALL_D3_PIN, EXTI_FALLING_EDGE, HallD3_Callback);
    Button_ConfigExtiInput(BTN_HALL_PORT, BTN_HALL_U3_PIN, EXTI_FALLING_EDGE, HallU3_Callback);
    Button_ConfigExtiInput(BTN_HALL_PORT, BTN_HALL_D4_PIN, EXTI_FALLING_EDGE, HallD4_Callback);
#endif

    Button_ConfigExtiInput(SENSOR_FLOOR_1_PORT, SENSOR_FLOOR_1_PIN, EXTI_FALLING_EDGE, Floor1_Callback);
    Button_ConfigExtiInput(SENSOR_FLOOR_2_PORT, SENSOR_FLOOR_2_PIN, EXTI_FALLING_EDGE, Floor2_Callback);
    Button_ConfigExtiInput(SENSOR_FLOOR_3_PORT, SENSOR_FLOOR_3_PIN, EXTI_FALLING_EDGE, Floor3_Callback);
    Button_ConfigExtiInput(SENSOR_FLOOR_4_PORT, SENSOR_FLOOR_4_PIN, EXTI_FALLING_EDGE, Floor4_Callback);
}

void ButtonHandlers_PollCabin(ElevatorControl_t *ctrl, uint32 current_time)
{
    (void)ctrl;
    (void)current_time;
}

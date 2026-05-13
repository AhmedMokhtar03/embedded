/**
 * main.c
 *
 * Integrated dual-elevator application:
 * - TIM2 periodic 1 ms scheduler interrupt
 * - EXTI-only inputs for buttons/sensors/emergency
 * - USART1 non-blocking telemetry every 500 ms
 * - SPI1 full-duplex IPC every 50 ms
 * - PWM motor LED speed output
 */

#include "Std_Types.h"
#include "board_config.h"
#include "SystemControl.h"
#include "Nvic.h"
#include "Gpio.h"
#include "Timer.h"
#include "Pwm.h"
#include "Usart.h"
#include "Spi.h"
#include "spi_packet.h"
#include "button_handlers.h"
#include "elevator_control.h"
#include "elevator_fsm.h"
#include "request_queue.h"

volatile uint32 system_tick = 0U;

static volatile uint8 flag_fsm_1ms = FALSE;
static volatile uint8 flag_spi_50ms = FALSE;
static volatile uint8 flag_uart_500ms = FALSE;

static ElevatorControl_t g_ctrl;

static uint8 spi_tx_buf[SPI_FRAME_SIZE];
static uint8 spi_rx_buf[SPI_FRAME_SIZE];
static volatile uint8 spi_rx_copy[SPI_FRAME_SIZE];
static volatile uint8 spi_rx_ready = FALSE;
static volatile uint8 spi_sequence = 0U;

static ElevatorConfig_t elevator_a_config = {
    .elevator_id = 1U,
    .is_master = TRUE,
    .port_motor_led = MOTOR_PWM_PORT,
    .pin_motor_led = MOTOR_PWM_PIN,
    .move_timeout_ms = 10000U,
    .door_timeout_ms = 3000U,
    .idle_timeout_ms = 15000U
};

static ElevatorConfig_t elevator_b_config = {
    .elevator_id = 2U,
    .is_master = FALSE,
    .port_motor_led = MOTOR_PWM_PORT,
    .pin_motor_led = MOTOR_PWM_PIN,
    .move_timeout_ms = 10000U,
    .door_timeout_ms = 3000U,
    .idle_timeout_ms = 15000U
};

static void Scheduler_1msCallback(void)
{
    system_tick++;
    flag_fsm_1ms = TRUE;

    if ((system_tick % SPI_EXCHANGE_PERIOD_MS) == 0U) {
        flag_spi_50ms = TRUE;
    }

    if ((system_tick % TELEMETRY_PERIOD_MS) == 0U) {
        flag_uart_500ms = TRUE;
    }
}

static uint8 HallCall_ToBit(uint8 floor, uint8 direction)
{
    if ((floor == 1U) && (direction == REQUEST_DIR_UP)) { return HALL_UP_FL1; }
    if ((floor == 2U) && (direction == REQUEST_DIR_DOWN)) { return HALL_DOWN_FL2; }
    if ((floor == 2U) && (direction == REQUEST_DIR_UP)) { return HALL_UP_FL2; }
    if ((floor == 3U) && (direction == REQUEST_DIR_DOWN)) { return HALL_DOWN_FL3; }
    if ((floor == 3U) && (direction == REQUEST_DIR_UP)) { return HALL_UP_FL3; }
    if ((floor == 4U) && (direction == REQUEST_DIR_DOWN)) { return HALL_DOWN_FL4; }
    return 0U;
}

static uint8 Master_GetAssignedHallMask(uint8 assigned_elevator)
{
    uint8 mask = 0U;
    uint8 i;

    for (i = 0U; i < REQUEST_QUEUE_SIZE; i++) {
        Request_t *req = &g_ctrl.request_queue.queue[i];

        if ((req->type == REQUEST_TYPE_EXTERNAL) &&
            (req->state == REQUEST_ASSIGNED) &&
            (req->assigned_to == assigned_elevator)) {
            mask |= HallCall_ToBit(req->floor, req->direction);
        }
    }

    return mask;
}

static void Slave_ApplyHallMask(uint8 hall_mask)
{
    if ((hall_mask & HALL_UP_FL1) != 0U)   { (void)ElevatorControl_AddInternalRequest(&g_ctrl, ELEVATOR_B, 1U); }
    if ((hall_mask & HALL_DOWN_FL2) != 0U) { (void)ElevatorControl_AddInternalRequest(&g_ctrl, ELEVATOR_B, 2U); }
    if ((hall_mask & HALL_UP_FL2) != 0U)   { (void)ElevatorControl_AddInternalRequest(&g_ctrl, ELEVATOR_B, 2U); }
    if ((hall_mask & HALL_DOWN_FL3) != 0U) { (void)ElevatorControl_AddInternalRequest(&g_ctrl, ELEVATOR_B, 3U); }
    if ((hall_mask & HALL_UP_FL3) != 0U)   { (void)ElevatorControl_AddInternalRequest(&g_ctrl, ELEVATOR_B, 3U); }
    if ((hall_mask & HALL_DOWN_FL4) != 0U) { (void)ElevatorControl_AddInternalRequest(&g_ctrl, ELEVATOR_B, 4U); }
}

static void CompleteServedHallRequests(void)
{
#if BOARD_IS_MASTER
    uint8 i;

    for (i = 0U; i < REQUEST_QUEUE_SIZE; i++) {
        Request_t *req = &g_ctrl.request_queue.queue[i];

        if ((req->type == REQUEST_TYPE_EXTERNAL) && (req->state == REQUEST_ASSIGNED)) {
            ElevatorFSM_t *fsm = &g_ctrl.elevators[req->assigned_to];

            /* For the remote elevator, only complete when we have fresh SPI data */
            if ((req->assigned_to < NUM_ELEVATORS) &&
                ((req->assigned_to == ELEVATOR_A) || (g_ctrl.last_remote_update[ELEVATOR_B] != 0U)) &&
                (fsm->current_floor == req->floor) &&
                ((fsm->state == ELEVATOR_DOORS_OPENING) ||
                 (fsm->state == ELEVATOR_DOORS_OPEN) ||
                 (fsm->state == ELEVATOR_DOORS_CLOSING) ||
                 ((fsm->state == ELEVATOR_IDLE) && (req->assigned_to == ELEVATOR_A)))) {
                (void)RequestQueue_Complete(&g_ctrl.request_queue, i);
            }
        }
    }
#endif
}

static void BuildLocalStatusFrame(uint8 local_elevator, uint8 hall_calls_for_remote, SpiFrameFields_t *frame)
{
    uint8 i;

    for (i = 0U; i < sizeof(SpiFrameFields_t); i++) {
        ((uint8*)frame)[i] = 0U;
    }

    ElevatorControl_GetStatusPacket(&g_ctrl, local_elevator, frame);
    frame->sequenceNum = spi_sequence++;
    frame->hallCalls = hall_calls_for_remote;

#if BOARD_IS_MASTER
    frame->assignedCalls = Master_GetAssignedHallMask(ELEVATOR_A);
#else
    frame->assignedCalls = 0U;
#endif

    if (g_ctrl.emergency_stop_active == TRUE) {
        frame->statusFlags |= SPI_FLAG_EMERGENCY;
    }

    if (g_ctrl.spi_comm_lost == TRUE) {
        frame->statusFlags |= SPI_FLAG_COMM_FAULT;
    }
}

static void Spi_CopyRxFromIsr(uint8 *rx, uint8 len)
{
    uint8 i;
    uint8 copy_len = (len < SPI_FRAME_SIZE) ? len : SPI_FRAME_SIZE;

    for (i = 0U; i < copy_len; i++) {
        spi_rx_copy[i] = rx[i];
    }

    spi_rx_ready = TRUE;
}

static void Spi_MasterDoneCallback(uint8 *rx, uint8 len)
{
    Spi_CopyRxFromIsr(rx, len);
}

static void Spi_SlaveDoneCallback(uint8 *rx, uint8 len)
{
    Spi_CopyRxFromIsr(rx, len);
}

static void ProcessReceivedSpiFrame(void)
{
    uint8 local_copy[SPI_FRAME_SIZE];
    SpiFrameFields_t frame;
    uint8 i;

    if (spi_rx_ready == FALSE) {
        return;
    }

    Enter_Critical();
    for (i = 0U; i < SPI_FRAME_SIZE; i++) {
        local_copy[i] = spi_rx_copy[i];
    }
    spi_rx_ready = FALSE;
    Exit_Critical();

    if (SpiFrame_Unpack(local_copy, &frame) == FALSE) {
        return;
    }

#if BOARD_IS_MASTER
    ElevatorControl_HandleRemotePacket(&g_ctrl, ELEVATOR_B, &frame);
#else
    ElevatorControl_HandleRemotePacket(&g_ctrl, ELEVATOR_A, &frame);

    if (g_ctrl.emergency_stop_active == FALSE) {
        Slave_ApplyHallMask(frame.hallCalls);
    }
#endif
}

static void StartOrRefreshSpiExchange(void)
{
    SpiFrameFields_t frame;

#if BOARD_IS_MASTER
    if (Spi_IsMasterBusy() == TRUE) {
        return;
    }

    BuildLocalStatusFrame(ELEVATOR_A, Master_GetAssignedHallMask(ELEVATOR_B), &frame);
    SpiFrame_Pack(&frame, spi_tx_buf);
    Spi_StartMasterTransfer(SPI_PERIPH_ID, spi_tx_buf, spi_rx_buf, SPI_FRAME_SIZE, Spi_MasterDoneCallback);
#else
    BuildLocalStatusFrame(ELEVATOR_B, 0U, &frame);
    SpiFrame_Pack(&frame, spi_tx_buf);
    Spi_SlavePreload(SPI_PERIPH_ID, spi_tx_buf, SPI_FRAME_SIZE);
#endif
}

static void MotorPwm_Init(void)
{
    Gpio_Init(MOTOR_PWM_PORT, MOTOR_PWM_PIN, GPIO_AF, GPIO_PUSH_PULL);
    Gpio_SetAF(MOTOR_PWM_PORT, MOTOR_PWM_PIN, MOTOR_PWM_AF);
    Pwm_Init(MOTOR_PWM_TIMER, MOTOR_PWM_CHANNEL, MOTOR_PWM_PSC, MOTOR_PWM_ARR);
    Pwm_SetDutyPercent(MOTOR_PWM_TIMER, MOTOR_PWM_CHANNEL, 0U);
    Pwm_Start(MOTOR_PWM_TIMER, MOTOR_PWM_CHANNEL);
}

static void MotorPwm_Update(void)
{
    uint8 local_elevator = (BOARD_IS_MASTER != 0U) ? ELEVATOR_A : ELEVATOR_B;
    uint8 duty = ElevatorFSM_GetMotorSpeed(&g_ctrl.elevators[local_elevator]);

    Pwm_SetDutyPercent(MOTOR_PWM_TIMER, MOTOR_PWM_CHANNEL, duty);
}

static void AppendString(char *dst, uint32 *idx, uint32 maxLen, const char *src)
{
    while ((src != (const char*)0) && (src[0] != '\0') && ((*idx + 1U) < maxLen))
    {
        dst[*idx] = src[0];
        (*idx)++;
        src++;
    }

    dst[*idx] = '\0';
}

static void AppendDigit(char *dst, uint32 *idx, uint32 maxLen, uint8 value)
{
    if ((*idx + 1U) < maxLen)
    {
        dst[*idx] = (char)('0' + value);
        (*idx)++;
        dst[*idx] = '\0';
    }
}

static void Append3Digits(char *dst, uint32 *idx, uint32 maxLen, uint8 value)
{
    AppendDigit(dst, idx, maxLen, (uint8)(value / 100U));
    AppendDigit(dst, idx, maxLen, (uint8)((value / 10U) % 10U));
    AppendDigit(dst, idx, maxLen, (uint8)(value % 10U));
}

static void Telemetry_Send(void)
{
    char line[128];
    uint32 idx = 0U;
    uint8 local_elevator = (BOARD_IS_MASTER != 0U) ? ELEVATOR_A : ELEVATOR_B;
    ElevatorFSM_t *fsm = &g_ctrl.elevators[local_elevator];

    line[0] = '\0';

#if BOARD_IS_MASTER
    AppendString(line, &idx, sizeof(line), "TEL MASTER A | ");
#else
    AppendString(line, &idx, sizeof(line), "TEL SLAVE B | ");
#endif

    AppendString(line, &idx, sizeof(line), "F=");
    AppendDigit(line, &idx, sizeof(line), fsm->current_floor);

    AppendString(line, &idx, sizeof(line), " ST=");
    AppendString(line, &idx, sizeof(line), ElevatorFSM_GetStateName(fsm->state));

    AppendString(line, &idx, sizeof(line), " PWM=");
    Append3Digits(line, &idx, sizeof(line), fsm->motor_speed);

    AppendString(line, &idx, sizeof(line), " COMM=");
    AppendString(line, &idx, sizeof(line), (g_ctrl.spi_comm_lost == TRUE) ? "LOST" : "OK");

    AppendString(line, &idx, sizeof(line), "\r\n");

    Usart1_TransmitString(line);
}

static void Hardware_Init(void)
{
    SystemControl_Init();
    Nvic_SetPriorityGrouping(3U);

    Nvic_SetPriority(IRQ_TIM2, 1U);
    Nvic_SetPriority(IRQ_SPI1, 1U);
    Nvic_SetPriority(IRQ_USART1, 3U);

    Usart1_Init();
    MotorPwm_Init();

#if BOARD_IS_MASTER
    Spi_Init(SPI_PERIPH_ID, SPI_MODE_MASTER, SPI_BAUD_RATE_DIV);
#else
    Spi_Init(SPI_PERIPH_ID, SPI_MODE_SLAVE, SPI_BAUD_RATE_DIV);
    Spi_StartSlaveReception(SPI_PERIPH_ID, Spi_SlaveDoneCallback, spi_rx_buf, SPI_FRAME_SIZE);
#endif
}

int main(void)
{
    Hardware_Init();

    ElevatorControl_Init(&g_ctrl, &elevator_a_config, &elevator_b_config);
    ButtonHandlers_SetControlContext(&g_ctrl);
    ButtonHandlers_Init();

    Timer_StartPeriodicMs(TIMER2, SCHEDULER_TICK_MS, Scheduler_1msCallback);

#if BOARD_IS_MASTER
    Usart1_TransmitString("MASTER Elevator A booted\r\n");
#else
    Usart1_TransmitString("SLAVE Elevator B booted\r\n");
    StartOrRefreshSpiExchange();
#endif

    while (1) {
        ProcessReceivedSpiFrame();

        if (flag_fsm_1ms == TRUE) {
            flag_fsm_1ms = FALSE;
            ElevatorControl_Update(&g_ctrl, system_tick);
            CompleteServedHallRequests();
            MotorPwm_Update();
        }

        if (flag_spi_50ms == TRUE) {
            flag_spi_50ms = FALSE;
            StartOrRefreshSpiExchange();
        }

        if (flag_uart_500ms == TRUE) {
            flag_uart_500ms = FALSE;
            Telemetry_Send();
        }
    }
}

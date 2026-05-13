/**
 * elevator_fsm.c
 *
 * Elevator FSM Implementation
 * Implements non-blocking elevator operation, time-based movement simulation,
 * PWM ramping, floor stepping, door handling, and emergency recovery.
 */

#include "elevator_fsm.h"
#include "request_queue.h"

/* External system tick variable - should be provided by main */
extern volatile uint32 system_tick;

#define ELEVATOR_TRAVEL_PER_FLOOR_MS 1000U
#define ELEVATOR_PWM_RAMP_PERIOD_MS  100U
#define ELEVATOR_PWM_STEP            10U
#define ELEVATOR_PWM_SLOW            20U
#define ELEVATOR_PWM_FULL            100U
#define DOOR_TRANSITION_TIME_MS      200U

/* State name lookup table */
static const char* state_names[] = {
    "IDLE",
    "MOVING_UP",
    "MOVING_DOWN",
    "DOORS_OPENING",
    "DOORS_OPEN",
    "DOORS_CLOSING",
    "FAULT",
    "EMERGENCY_STOP"
};

static uint8 ElevatorFSM_Distance(uint8 a, uint8 b)
{
    return (a > b) ? (uint8)(a - b) : (uint8)(b - a);
}

static void ElevatorFSM_EnterState(ElevatorFSM_t *fsm, ElevatorState_t new_state, uint32 now)
{
    if (fsm->state != new_state) {
        fsm->prev_state = fsm->state;
        fsm->state = new_state;
        fsm->state_entry_time = now;
    }
}

static uint8 ElevatorFSM_SelectNextTarget(const ElevatorFSM_t *fsm)
{
    uint8 best_floor = 0U;
    uint8 best_dist = 0xFFU;
    uint8 floor;

    if (fsm->floor_requests == 0U) {
        return 0U;
    }

    /* Continue in the current direction first to avoid reversing unnecessarily. */
    if (fsm->direction == DIRECTION_UP_ONLY) {
        for (floor = fsm->current_floor; floor <= 4U; floor++) {
            if ((fsm->floor_requests & (uint8)(1U << (floor - 1U))) != 0U) {
                return floor;
            }
        }
    } else if (fsm->direction == DIRECTION_DOWN_ONLY) {
        for (floor = fsm->current_floor; floor >= 1U; floor--) {
            if ((fsm->floor_requests & (uint8)(1U << (floor - 1U))) != 0U) {
                return floor;
            }
            if (floor == 1U) { break; }
        }
    }

    /* If idle/no directional candidate, choose nearest pending floor. */
    for (floor = 1U; floor <= 4U; floor++) {
        if ((fsm->floor_requests & (uint8)(1U << (floor - 1U))) != 0U) {
            uint8 dist = ElevatorFSM_Distance(fsm->current_floor, floor);
            if (dist < best_dist) {
                best_dist = dist;
                best_floor = floor;
            }
        }
    }

    return best_floor;
}

static void ElevatorFSM_StartMovement(ElevatorFSM_t *fsm, uint8 target_floor, uint32 now)
{
    fsm->target_floor = target_floor;
    fsm->motor_running = TRUE;
    fsm->motor_speed = ELEVATOR_PWM_SLOW;
    fsm->last_floor_step_time = now;
    fsm->last_pwm_ramp_time = now;
    fsm->last_activity_time = now;

    if (target_floor > fsm->current_floor) {
        fsm->direction = DIRECTION_UP_ONLY;
        ElevatorFSM_EnterState(fsm, ELEVATOR_MOVING_UP, now);
    } else if (target_floor < fsm->current_floor) {
        fsm->direction = DIRECTION_DOWN_ONLY;
        ElevatorFSM_EnterState(fsm, ELEVATOR_MOVING_DOWN, now);
    } else {
        fsm->motor_running = FALSE;
        fsm->motor_speed = 0U;
        fsm->direction = DIRECTION_NONE;
        fsm->floor_requests &= (uint8)~(1U << (target_floor - 1U));
        ElevatorFSM_EnterState(fsm, ELEVATOR_DOORS_OPENING, now);
    }
}

static void ElevatorFSM_UpdatePwmRamp(ElevatorFSM_t *fsm, uint32 now)
{
    if (fsm->motor_running == FALSE) {
        fsm->motor_speed = 0U;
        return;
    }

    uint8 is_last_segment = FALSE;
    if ((fsm->state == ELEVATOR_MOVING_UP) && ((fsm->current_floor + 1U) == fsm->target_floor)) {
        is_last_segment = TRUE;
    } else if ((fsm->state == ELEVATOR_MOVING_DOWN) && (fsm->current_floor > 0U) && ((fsm->current_floor - 1U) == fsm->target_floor)) {
        is_last_segment = TRUE;
    }

    uint32 time_in_segment = now - fsm->last_floor_step_time;
    uint32 decel_time = ELEVATOR_TRAVEL_PER_FLOOR_MS - ELEVATOR_PWM_RAMP_PERIOD_MS;

    if ((is_last_segment == TRUE) && (time_in_segment >= decel_time)) {
        fsm->motor_speed = ELEVATOR_PWM_SLOW;
    } else {
        if ((now - fsm->last_pwm_ramp_time) >= ELEVATOR_PWM_RAMP_PERIOD_MS) {
            fsm->last_pwm_ramp_time = now;

            if (fsm->motor_speed < ELEVATOR_PWM_SLOW) {
                fsm->motor_speed = ELEVATOR_PWM_SLOW;
            } else if (fsm->motor_speed < ELEVATOR_PWM_FULL) {
                fsm->motor_speed = ELEVATOR_PWM_FULL;
            }
        }
    }
}

static void ElevatorFSM_ArriveAtTarget(ElevatorFSM_t *fsm, uint32 now)
{
    fsm->current_floor = fsm->target_floor;
    fsm->floor_sensors = (uint8)(1U << (fsm->current_floor - 1U));
    fsm->floor_requests &= (uint8)~(1U << (fsm->target_floor - 1U));
    fsm->assigned_requests &= (uint8)~(1U << (fsm->target_floor - 1U));
    fsm->motor_speed = 0U;
    fsm->motor_running = FALSE;
    fsm->last_activity_time = now;
    ElevatorFSM_EnterState(fsm, ELEVATOR_DOORS_OPENING, now);
}

static void ElevatorFSM_UpdateMovement(ElevatorFSM_t *fsm, uint32 now)
{
    ElevatorFSM_UpdatePwmRamp(fsm, now);

    if ((now - fsm->last_floor_step_time) >= ELEVATOR_TRAVEL_PER_FLOOR_MS) {
        fsm->last_floor_step_time = now;

        if ((fsm->state == ELEVATOR_MOVING_UP) && (fsm->current_floor < 4U)) {
            fsm->current_floor++;
        } else if ((fsm->state == ELEVATOR_MOVING_DOWN) && (fsm->current_floor > 1U)) {
            fsm->current_floor--;
        }

        fsm->floor_sensors = (uint8)(1U << (fsm->current_floor - 1U));
    }

    if (((fsm->state == ELEVATOR_MOVING_UP) && (fsm->current_floor >= fsm->target_floor)) ||
        ((fsm->state == ELEVATOR_MOVING_DOWN) && (fsm->current_floor <= fsm->target_floor))) {
        ElevatorFSM_ArriveAtTarget(fsm, now);
    }
}

/**
 * Initialize the elevator FSM
 */
void ElevatorFSM_Init(ElevatorFSM_t *fsm, const ElevatorConfig_t *config) {
    if (fsm == NULL || config == NULL) {
        return;
    }

    fsm->elevator_id = config->elevator_id;
    fsm->state = ELEVATOR_IDLE;
    fsm->prev_state = ELEVATOR_IDLE;
    fsm->current_floor = 1U;
    fsm->target_floor = 1U;
    fsm->direction = DIRECTION_NONE;
    fsm->door_state = DOOR_CLOSED;

    fsm->motor_speed = 0U;
    fsm->motor_running = FALSE;
    fsm->door_open = FALSE;
    fsm->door_open_time = 0U;

    fsm->floor_sensors = 0x01U;
    fsm->floor_requests = 0x00U;
    fsm->assigned_requests = 0x00U;

    fsm->state_entry_time = system_tick;
    fsm->last_activity_time = system_tick;
    fsm->last_floor_step_time = system_tick;
    fsm->last_pwm_ramp_time = system_tick;

    fsm->fault_code = FAULT_NONE;
    fsm->emergency_stop_active = FALSE;

    fsm->spi_enabled = FALSE;
    fsm->spi_rx_ready = FALSE;

    fsm->config = *config;
}

/**
 * Main FSM update function
 */
void ElevatorFSM_Update(ElevatorFSM_t *fsm, volatile uint32 current_time) {
    if (fsm == NULL) {
        return;
    }

    uint32 now = (uint32)current_time;
    uint32 time_in_state = now - fsm->state_entry_time;

    if (fsm->emergency_stop_active) {
        fsm->prev_state = fsm->state;
        fsm->state = ELEVATOR_EMERGENCY_STOP;
        fsm->motor_speed = 0U;
        fsm->motor_running = FALSE;
        fsm->direction = DIRECTION_NONE;
        return;
    }

    switch (fsm->state) {
        case ELEVATOR_IDLE: {
            uint8 next_target = ElevatorFSM_SelectNextTarget(fsm);
            fsm->motor_speed = 0U;
            fsm->motor_running = FALSE;
            fsm->direction = DIRECTION_NONE;
            if (next_target != 0U) {
                ElevatorFSM_StartMovement(fsm, next_target, now);
            }
            break;
        }

        case ELEVATOR_MOVING_UP:
        case ELEVATOR_MOVING_DOWN:
            if (time_in_state > fsm->config.move_timeout_ms) {
                fsm->fault_code = FAULT_MOTOR_ERROR;
                fsm->motor_speed = 0U;
                fsm->motor_running = FALSE;
                fsm->direction = DIRECTION_NONE;
                ElevatorFSM_EnterState(fsm, ELEVATOR_FAULT, now);
            } else {
                ElevatorFSM_UpdateMovement(fsm, now);
            }
            break;

        case ELEVATOR_DOORS_OPENING:
            fsm->motor_speed = 0U;
            fsm->motor_running = FALSE;
            fsm->door_state = DOOR_OPENING;
            if (time_in_state >= DOOR_TRANSITION_TIME_MS) {
                fsm->door_state = DOOR_OPEN;
                fsm->door_open = TRUE;
                fsm->door_open_time = now;
                ElevatorFSM_EnterState(fsm, ELEVATOR_DOORS_OPEN, now);
            }
            break;

        case ELEVATOR_DOORS_OPEN:
            fsm->motor_speed = 0U;
            fsm->motor_running = FALSE;
            if (time_in_state >= fsm->config.door_timeout_ms) {
                fsm->door_state = DOOR_CLOSING;
                ElevatorFSM_EnterState(fsm, ELEVATOR_DOORS_CLOSING, now);
            }
            break;

        case ELEVATOR_DOORS_CLOSING:
            fsm->motor_speed = 0U;
            fsm->motor_running = FALSE;
            if (time_in_state >= DOOR_TRANSITION_TIME_MS) {
                fsm->door_state = DOOR_CLOSED;
                fsm->door_open = FALSE;
                ElevatorFSM_EnterState(fsm, ELEVATOR_IDLE, now);
            }
            break;

        case ELEVATOR_FAULT:
            fsm->motor_speed = 0U;
            fsm->motor_running = FALSE;
            fsm->direction = DIRECTION_NONE;
            break;

        case ELEVATOR_EMERGENCY_STOP:
            fsm->motor_speed = 0U;
            fsm->motor_running = FALSE;
            fsm->direction = DIRECTION_NONE;
            break;

        default:
            ElevatorFSM_EnterState(fsm, ELEVATOR_IDLE, now);
            break;
    }
}

/**
 * Process a floor request
 */
boolean ElevatorFSM_AddFloorRequest(ElevatorFSM_t *fsm, uint8 floor, uint8 direction) {
    (void)direction;

    if (fsm == NULL || floor < 1U || floor > 4U) {
        return FALSE;
    }

    if ((fsm->emergency_stop_active == TRUE) || (fsm->fault_code != FAULT_NONE)) {
        return FALSE;
    }

    /* Prevent door "bounce" from SPI lag or repeated button presses */
    if (floor == fsm->current_floor) {
        if (fsm->state == ELEVATOR_DOORS_OPENING || fsm->state == ELEVATOR_DOORS_OPEN) {
            return TRUE;
        } else if (fsm->state == ELEVATOR_DOORS_CLOSING) {
            /* Smoothly reopen doors if someone presses the button while they are closing */
            ElevatorFSM_EnterState(fsm, ELEVATOR_DOORS_OPENING, system_tick);
            return TRUE;
        }
    }

    fsm->floor_requests |= (uint8)(1U << (floor - 1U));
    fsm->assigned_requests |= (uint8)(1U << (floor - 1U));

    /* Dynamically update the immediate target if the new request is on our current path */
    if ((fsm->state == ELEVATOR_MOVING_UP) && (floor > fsm->current_floor) && (floor < fsm->target_floor)) {
        fsm->target_floor = floor;
    } else if ((fsm->state == ELEVATOR_MOVING_DOWN) && (floor < fsm->current_floor) && (floor > fsm->target_floor)) {
        fsm->target_floor = floor;
    }

    return TRUE;
}

/**
 * Trigger emergency stop
 */
void ElevatorFSM_EmergencyStop(ElevatorFSM_t *fsm) {
    if (fsm != NULL) {
        fsm->emergency_stop_active = TRUE;
        fsm->motor_speed = 0U;
        fsm->motor_running = FALSE;
        fsm->direction = DIRECTION_NONE;
    }
}

/**
 * Clear emergency stop condition
 */
void ElevatorFSM_ClearEmergency(ElevatorFSM_t *fsm) {
    if (fsm != NULL) {
        fsm->emergency_stop_active = FALSE;
        fsm->state = ELEVATOR_IDLE;
        fsm->prev_state = ELEVATOR_EMERGENCY_STOP;
        fsm->target_floor = fsm->current_floor;
        fsm->direction = DIRECTION_NONE;
        fsm->door_state = DOOR_CLOSED;
        fsm->door_open = FALSE;
        fsm->motor_speed = 0U;
        fsm->motor_running = FALSE;
        fsm->floor_requests = 0U;
        fsm->assigned_requests = 0U;
        fsm->fault_code = FAULT_NONE;
        fsm->state_entry_time = system_tick;
        fsm->last_activity_time = system_tick;
        fsm->last_floor_step_time = system_tick;
        fsm->last_pwm_ramp_time = system_tick;
    }
}

/**
 * Update current floor based on sensor input
 */
void ElevatorFSM_UpdateFloor(ElevatorFSM_t *fsm, uint8 floor) {
    if (fsm != NULL && floor >= 1U && floor <= 4U) {
        fsm->current_floor = floor;
        fsm->floor_sensors = (uint8)(1U << (floor - 1U));
        fsm->last_floor_step_time = system_tick;
    }
}

/**
 * Handle incoming SPI packet from other elevator
 */
void ElevatorFSM_HandleRemoteStatus(ElevatorFSM_t *fsm, const SpiFrameFields_t *remote_frame) {
    if (fsm == NULL || remote_frame == NULL) {
        return;
    }

    switch (remote_frame->elevatorState) {
        case SPI_STATE_MOVING_UP:     fsm->state = ELEVATOR_MOVING_UP;        break;
        case SPI_STATE_MOVING_DOWN:   fsm->state = ELEVATOR_MOVING_DOWN;      break;
        case SPI_STATE_DOORS_OPEN:    fsm->state = ELEVATOR_DOORS_OPEN;       break;
        case SPI_STATE_DOOR_CLOSING:  fsm->state = ELEVATOR_DOORS_CLOSING;    break;
        case SPI_STATE_EMERGENCY:     fsm->state = ELEVATOR_EMERGENCY_STOP;   break;
        case SPI_STATE_IDLE:
        default:                      fsm->state = ELEVATOR_IDLE;             break;
    }

    if ((remote_frame->currentFloor >= 1U) && (remote_frame->currentFloor <= 4U)) {
        fsm->current_floor = remote_frame->currentFloor;
        fsm->floor_sensors = (uint8)(1U << (remote_frame->currentFloor - 1U));
    }

    switch (remote_frame->direction) {
        case SPI_DIR_UP:   fsm->direction = DIRECTION_UP_ONLY;   break;
        case SPI_DIR_DOWN: fsm->direction = DIRECTION_DOWN_ONLY; break;
        default:           fsm->direction = DIRECTION_NONE;      break;
    }

    fsm->floor_requests = (remote_frame->cabinRequests & 0x0FU);
    fsm->door_open = ((remote_frame->statusFlags & SPI_FLAG_DOOR_OPEN) != 0U) ? TRUE : FALSE;
    fsm->door_state = (fsm->door_open == TRUE) ? DOOR_OPEN : DOOR_CLOSED;
    fsm->emergency_stop_active = ((remote_frame->statusFlags & SPI_FLAG_EMERGENCY) != 0U) ? TRUE : FALSE;
    fsm->motor_running = ((fsm->state == ELEVATOR_MOVING_UP) || (fsm->state == ELEVATOR_MOVING_DOWN)) ? TRUE : FALSE;
    fsm->motor_speed = (fsm->motor_running == TRUE) ? ELEVATOR_PWM_FULL : 0U;
}

/**
 * Generate status packet for SPI transmission
 */
void ElevatorFSM_GenerateStatusPacket(ElevatorFSM_t *fsm, SpiFrameFields_t *frame) {
    if (fsm == NULL || frame == NULL) {
        return;
    }

    switch (fsm->state) {
        case ELEVATOR_MOVING_UP:       frame->elevatorState = SPI_STATE_MOVING_UP;      break;
        case ELEVATOR_MOVING_DOWN:     frame->elevatorState = SPI_STATE_MOVING_DOWN;    break;
        case ELEVATOR_DOORS_OPENING:
        case ELEVATOR_DOORS_OPEN:      frame->elevatorState = SPI_STATE_DOORS_OPEN;     break;
        case ELEVATOR_DOORS_CLOSING:   frame->elevatorState = SPI_STATE_DOOR_CLOSING;   break;
        case ELEVATOR_EMERGENCY_STOP:  frame->elevatorState = SPI_STATE_EMERGENCY;      break;
        default:                       frame->elevatorState = SPI_STATE_IDLE;           break;
    }

    frame->currentFloor   = fsm->current_floor;
    if (fsm->direction == DIRECTION_UP_ONLY) {
        frame->direction = SPI_DIR_UP;
    } else if (fsm->direction == DIRECTION_DOWN_ONLY) {
        frame->direction = SPI_DIR_DOWN;
    } else {
        frame->direction = SPI_DIR_NONE;
    }
    frame->cabinRequests  = fsm->floor_requests & 0x0FU;
    frame->assignedCalls  = 0U;
    frame->hallCalls      = 0U;
    frame->statusFlags    = 0U;
    if (fsm->emergency_stop_active == TRUE) {
        frame->statusFlags |= SPI_FLAG_EMERGENCY;
    }
    if (fsm->door_state != DOOR_CLOSED) {
        frame->statusFlags |= SPI_FLAG_DOOR_OPEN;
    }
}

ElevatorState_t ElevatorFSM_GetState(const ElevatorFSM_t *fsm) {
    if (fsm == NULL) {
        return ELEVATOR_IDLE;
    }
    return fsm->state;
}

uint8 ElevatorFSM_GetFloor(const ElevatorFSM_t *fsm) {
    if (fsm == NULL) {
        return 1U;
    }
    return fsm->current_floor;
}

boolean ElevatorFSM_IsIdle(const ElevatorFSM_t *fsm) {
    if (fsm == NULL) {
        return FALSE;
    }
    return (fsm->state == ELEVATOR_IDLE);
}

boolean ElevatorFSM_IsMoving(const ElevatorFSM_t *fsm) {
    if (fsm == NULL) {
        return FALSE;
    }
    return (fsm->state == ELEVATOR_MOVING_UP || fsm->state == ELEVATOR_MOVING_DOWN);
}

boolean ElevatorFSM_DoorsOpen(const ElevatorFSM_t *fsm) {
    if (fsm == NULL) {
        return FALSE;
    }
    return (fsm->door_open == TRUE);
}

uint8 ElevatorFSM_GetMotorSpeed(const ElevatorFSM_t *fsm) {
    if (fsm == NULL) {
        return 0U;
    }
    return fsm->motor_speed;
}

boolean ElevatorFSM_HasPendingRequests(const ElevatorFSM_t *fsm) {
    if (fsm == NULL) {
        return FALSE;
    }
    return (fsm->floor_requests != 0U);
}

const char* ElevatorFSM_GetStateName(ElevatorState_t state) {
    if (state < sizeof(state_names) / sizeof(state_names[0])) {
        return state_names[state];
    }
    return "UNKNOWN";
}

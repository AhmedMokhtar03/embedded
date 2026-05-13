/**
 * elevator_fsm.h
 *
 * Elevator Finite State Machine
 * Implements the core FSM for elevator control with states:
 * IDLE, MOVING_UP, MOVING_DOWN, DOORS_OPEN, FAULT, EMERGENCY
 *
 * Each elevator runs its own FSM instance
 */

#ifndef ELEVATOR_FSM_H
#define ELEVATOR_FSM_H

#include "Std_Types.h"
#include "spi_packet.h"

/* ========== Elevator FSM States ========== */
typedef enum {
    ELEVATOR_IDLE = 0x00U,
    ELEVATOR_MOVING_UP = 0x01U,
    ELEVATOR_MOVING_DOWN = 0x02U,
    ELEVATOR_DOORS_OPENING = 0x03U,
    ELEVATOR_DOORS_OPEN = 0x04U,
    ELEVATOR_DOORS_CLOSING = 0x05U,
    ELEVATOR_FAULT = 0x06U,
    ELEVATOR_EMERGENCY_STOP = 0x07U
} ElevatorState_t;

/* ========== Elevator Direction ========== */
typedef enum {
    DIRECTION_NONE = 0x00U,
    DIRECTION_UP_ONLY = 0x01U,
    DIRECTION_DOWN_ONLY = 0x02U,
    DIRECTION_BOTH = 0x03U
} ElevatorDirection_t;

/* ========== Door States ========== */
typedef enum {
    DOOR_IDLE = 0x00U,
    DOOR_OPENING = 0x01U,
    DOOR_OPEN = 0x02U,
    DOOR_CLOSING = 0x03U,
    DOOR_CLOSED = 0x04U,
    DOOR_FAULT = 0x05U
} DoorState_t;

/* ========== Fault Codes ========== */
#define FAULT_NONE          0U
#define FAULT_MOTOR_ERROR   1U
#define FAULT_SENSOR_ERROR  2U
#define FAULT_DOOR_ERROR    3U

/* ========== Elevator Configuration ========== */
typedef struct {
    uint8 elevator_id;          /* 1 or 2 */
    uint8 is_master;            /* TRUE for Master MCU (Dispatcher) */
    uint8 port_motor_led;       /* GPIO port for motor LED */
    uint8 pin_motor_led;        /* GPIO pin for motor LED */
    uint32 move_timeout_ms;     /* Movement timeout in ms */
    uint32 door_timeout_ms;     /* Door operation timeout in ms */
    uint32 idle_timeout_ms;     /* Idle timeout before return to floor 1 */
} ElevatorConfig_t;

/* ========== Elevator Context (FSM Instance) ========== */
typedef struct {
    uint8 elevator_id;
    ElevatorState_t state;
    ElevatorState_t prev_state;
    uint8 current_floor;
    uint8 target_floor;
    ElevatorDirection_t direction;
    DoorState_t door_state;
    
    /* Motor control */
    uint8 motor_speed;          /* 0-100% PWM duty cycle */
    volatile uint8 motor_running;
    
    /* Door control */
    volatile uint8 door_open;
    volatile uint32 door_open_time;
    
    /* Floor sensors and indicators */
    volatile uint8 floor_sensors;  /* Bitmask of floor presence sensors */
    
    /* Request tracking */
    uint8 floor_requests;       /* Bitmask of pending requests */
    uint8 assigned_requests;    /* Bitmask of assigned requests */
    
    /* Timing */
    volatile uint32 state_entry_time;
    volatile uint32 last_activity_time;
    volatile uint32 last_floor_step_time;
    volatile uint32 last_pwm_ramp_time;
    
    /* Fault and emergency */
    volatile uint8 fault_code;
    volatile uint8 emergency_stop_active;
    
    /* Communication */
    volatile uint8 spi_enabled;
    volatile uint8 spi_rx_ready;
    
    /* Configuration */
    ElevatorConfig_t config;
} ElevatorFSM_t;

/* ========== Function Prototypes ========== */

/**
 * Initialize the elevator FSM
 * @param fsm Pointer to FSM instance
 * @param config Pointer to configuration
 */
void ElevatorFSM_Init(ElevatorFSM_t *fsm, const ElevatorConfig_t *config);

/**
 * Main FSM update function - call periodically from main loop or timer
 * @param fsm Pointer to FSM instance
 * @param current_time Current system time in ms
 */
void ElevatorFSM_Update(ElevatorFSM_t *fsm, volatile uint32 current_time);

/**
 * Process a floor request
 * @param fsm Pointer to FSM instance
 * @param floor Target floor (1-4)
 * @param direction Direction (UP / DOWN / BOTH)
 * @return TRUE if request added, FALSE if failed
 */
boolean ElevatorFSM_AddFloorRequest(ElevatorFSM_t *fsm, uint8 floor, uint8 direction);

/**
 * Trigger emergency stop
 * @param fsm Pointer to FSM instance
 */
void ElevatorFSM_EmergencyStop(ElevatorFSM_t *fsm);

/**
 * Clear emergency stop condition
 * @param fsm Pointer to FSM instance
 */
void ElevatorFSM_ClearEmergency(ElevatorFSM_t *fsm);

/**
 * Update current floor based on sensor input
 * @param fsm Pointer to FSM instance
 * @param floor Current floor (1-4)
 */
void ElevatorFSM_UpdateFloor(ElevatorFSM_t *fsm, uint8 floor);

/**
 * Handle incoming SPI packet from other elevator
 * @param fsm Pointer to FSM instance
 * @param remote_packet Packet from remote elevator
 */
void ElevatorFSM_HandleRemoteStatus(ElevatorFSM_t *fsm, const SpiFrameFields_t *remote_frame);

/**
 * Generate status packet for SPI transmission
 * @param fsm Pointer to FSM instance
 * @param packet Pointer to output packet
 */
void ElevatorFSM_GenerateStatusPacket(ElevatorFSM_t *fsm, SpiFrameFields_t *frame);

/**
 * Get current FSM state
 * @param fsm Pointer to FSM instance
 * @return Current state
 */
ElevatorState_t ElevatorFSM_GetState(const ElevatorFSM_t *fsm);

/**
 * Get current floor
 * @param fsm Pointer to FSM instance
 * @return Current floor (1-4)
 */
uint8 ElevatorFSM_GetFloor(const ElevatorFSM_t *fsm);

/**
 * Check if elevator is idle
 * @param fsm Pointer to FSM instance
 * @return TRUE if idle, FALSE otherwise
 */
boolean ElevatorFSM_IsIdle(const ElevatorFSM_t *fsm);

/**
 * Check if elevator is moving
 * @param fsm Pointer to FSM instance
 * @return TRUE if moving, FALSE otherwise
 */
boolean ElevatorFSM_IsMoving(const ElevatorFSM_t *fsm);

/**
 * Check if doors are open
 * @param fsm Pointer to FSM instance
 * @return TRUE if doors open, FALSE otherwise
 */
boolean ElevatorFSM_DoorsOpen(const ElevatorFSM_t *fsm);

/**
 * Get motor speed (for PWM control)
 * @param fsm Pointer to FSM instance
 * @return Motor speed 0-100%
 */
uint8 ElevatorFSM_GetMotorSpeed(const ElevatorFSM_t *fsm);

/**
 * Check if pending requests exist
 * @param fsm Pointer to FSM instance
 * @return TRUE if pending requests, FALSE otherwise
 */
boolean ElevatorFSM_HasPendingRequests(const ElevatorFSM_t *fsm);

/**
 * Get FSM state name (for debugging)
 * @param state FSM state
 * @return Pointer to state name string
 */
const char* ElevatorFSM_GetStateName(ElevatorState_t state);

#endif /* ELEVATOR_FSM_H */

/**
 * elevator_control.h
 *
 * Elevator Control System
 * Implements Master MCU task allocation algorithm and overall system coordination
 * Mandated allocation rules:
 * 1. Comm Fault: Master takes all calls; Slave enters Independent mode
 * 2. Immediate: If elevator at floor and IDLE, assign to it
 * 3. Perfect Match: Elevator moving towards floor in same direction
 * 4. Passed Match: Elevator in same direction but passed the floor (lower priority)
 * 5. Opposite Dir: Do NOT assign until finishes current path
 * 6. Idle: Assign to nearest IDLE elevator
 */

#ifndef ELEVATOR_CONTROL_H
#define ELEVATOR_CONTROL_H

#include "Std_Types.h"
#include "elevator_fsm.h"
#include "request_queue.h"
#include "spi_packet.h"

/* ========== Control Constants ========== */
#define NUM_ELEVATORS           2U
#define ELEVATOR_A              0U
#define ELEVATOR_B              1U
#define SPI_TIMEOUT_MS          100U    /* SPI communication timeout */
#define ALLOCATION_PERIOD_MS    50U     /* Task allocation check period */

/* ========== System Modes ========== */
#define MODE_NORMAL             0x00U
#define MODE_COMMUNICATION_LOST 0x01U
#define MODE_EMERGENCY          0x02U

/* ========== System Context ========== */
typedef struct {
    ElevatorFSM_t elevators[NUM_ELEVATORS];
    RequestQueue_t request_queue;
    
    /* Master-specific data */
    SpiFrameFields_t remote_status[NUM_ELEVATORS];   /* Last received status from remote elevator */
    volatile uint32 last_remote_update[NUM_ELEVATORS];
    volatile uint8 spi_comm_lost;
    
    /* System state */
    uint8 system_mode;
    volatile uint8 emergency_stop_active;
    volatile uint32 last_allocation_time;
    
    /* Telemetry */
    volatile uint32 system_tick;
    volatile uint32 button_press_count;
} ElevatorControl_t;

/* ========== Function Prototypes ========== */

/**
 * Initialize the entire elevator control system
 * @param ctrl Pointer to control system context
 * @param config_a Configuration for Elevator A
 * @param config_b Configuration for Elevator B
 */
void ElevatorControl_Init(ElevatorControl_t *ctrl, 
                         const ElevatorConfig_t *config_a,
                         const ElevatorConfig_t *config_b);

/**
 * Main system update - call periodically from timer or main loop
 * @param ctrl Pointer to control system context
 * @param current_time Current system time in ms
 */
void ElevatorControl_Update(ElevatorControl_t *ctrl, volatile uint32 current_time);

/**
 * Master: Run task allocation algorithm
 * Implements mandated allocation rules
 * @param ctrl Pointer to control system context
 */
void ElevatorControl_AllocateTasks(ElevatorControl_t *ctrl);

/**
 * Add floor request from internal cabin button
 * @param ctrl Pointer to control system context
 * @param elevator_id Elevator ID (0 or 1)
 * @param floor Target floor (1-4)
 * @return TRUE if successful
 */
boolean ElevatorControl_AddInternalRequest(ElevatorControl_t *ctrl, uint8 elevator_id, uint8 floor);

/**
 * Add floor request from external hallway call (Master MCU only)
 * @param ctrl Pointer to control system context
 * @param floor Target floor (1-4)
 * @param direction Direction (UP / DOWN / BOTH)
 * @return TRUE if successful
 */
boolean ElevatorControl_AddExternalRequest(ElevatorControl_t *ctrl, uint8 floor, uint8 direction);

/**
 * Handle emergency stop button press (all elevators stop)
 * @param ctrl Pointer to control system context
 */
void ElevatorControl_EmergencyStop(ElevatorControl_t *ctrl);

/**
 * Clear emergency stop condition
 * @param ctrl Pointer to control system context
 */
void ElevatorControl_ClearEmergency(ElevatorControl_t *ctrl);

/**
 * Update floor sensor input for an elevator
 * @param ctrl Pointer to control system context
 * @param elevator_id Elevator ID
 * @param floor Current floor (1-4)
 */
void ElevatorControl_UpdateFloorSensor(ElevatorControl_t *ctrl, uint8 elevator_id, uint8 floor);

/**
 * Handle incoming SPI packet from remote MCU
 * @param ctrl Pointer to control system context
 * @param elevator_id Elevator ID
 * @param packet Received packet
 */
void ElevatorControl_HandleRemotePacket(ElevatorControl_t *ctrl, uint8 elevator_id, const SpiFrameFields_t *frame);

/**
 * Get status packet to send to remote MCU
 * @param ctrl Pointer to control system context
 * @param elevator_id Elevator ID
 * @param packet Output packet to fill
 */
void ElevatorControl_GetStatusPacket(ElevatorControl_t *ctrl, uint8 elevator_id, SpiFrameFields_t *frame);

/**
 * Check if communication with remote MCU is lost
 * @param ctrl Pointer to control system context
 * @return TRUE if lost, FALSE if OK
 */
boolean ElevatorControl_IsCommLost(const ElevatorControl_t *ctrl);

/**
 * Get elevator FSM instance
 * @param ctrl Pointer to control system context
 * @param elevator_id Elevator ID
 * @return Pointer to elevator FSM
 */
ElevatorFSM_t* ElevatorControl_GetElevator(ElevatorControl_t *ctrl, uint8 elevator_id);

/**
 * Get system mode
 * @param ctrl Pointer to control system context
 * @return Current system mode
 */
uint8 ElevatorControl_GetSystemMode(const ElevatorControl_t *ctrl);

/**
 * Get request queue
 * @param ctrl Pointer to control system context
 * @return Pointer to request queue
 */
RequestQueue_t* ElevatorControl_GetRequestQueue(ElevatorControl_t *ctrl);

/**
 * Distance between two floors
 * @param floor1 First floor
 * @param floor2 Second floor
 * @return Distance (number of floors)
 */
uint8 ElevatorControl_GetDistance(uint8 floor1, uint8 floor2);

/**
 * Check if elevator is at floor and idle
 * @param fsm Elevator FSM
 * @param floor Floor to check
 * @return TRUE if at floor and idle
 */
boolean ElevatorControl_IsAtFloorIdle(const ElevatorFSM_t *fsm, uint8 floor);

/**
 * Check if elevator is moving towards floor in given direction
 * @param fsm Elevator FSM
 * @param floor Floor to check
 * @param direction Direction (UP / DOWN)
 * @return TRUE if moving towards floor in direction
 */
boolean ElevatorControl_IsMovingTowards(const ElevatorFSM_t *fsm, uint8 floor, uint8 direction);

/**
 * Check if elevator has passed floor while moving in direction
 * @param fsm Elevator FSM
 * @param floor Floor to check
 * @param direction Direction (UP / DOWN)
 * @return TRUE if passed floor
 */
boolean ElevatorControl_HasPassed(const ElevatorFSM_t *fsm, uint8 floor, uint8 direction);

/**
 * Check if elevator is moving away from floor
 * @param fsm Elevator FSM
 * @param floor Floor to check
 * @return TRUE if moving away
 */
boolean ElevatorControl_IsMovingAway(const ElevatorFSM_t *fsm, uint8 floor);

/**
 * Find nearest idle elevator to a floor
 * @param ctrl Pointer to control system context
 * @param floor Reference floor
 * @return Elevator ID (0 or 1) of nearest idle, or 0xFF if none
 */
uint8 ElevatorControl_FindNearestIdle(const ElevatorControl_t *ctrl, uint8 floor);

#endif /* ELEVATOR_CONTROL_H */

/**
 * elevator_control.c
 *
 * Elevator Control System Implementation
 * Implements mandated task allocation algorithm
 */

#include "elevator_control.h"
#include "board_config.h"

/**
 * Initialize the entire elevator control system
 */
void ElevatorControl_Init(ElevatorControl_t *ctrl, 
                         const ElevatorConfig_t *config_a,
                         const ElevatorConfig_t *config_b) {
    if (ctrl == NULL || config_a == NULL || config_b == NULL) {
        return;
    }
    
    /* Initialize both elevators */
    ElevatorFSM_Init(&ctrl->elevators[ELEVATOR_A], config_a);
    ElevatorFSM_Init(&ctrl->elevators[ELEVATOR_B], config_b);
    
    /* Initialize request queue */
    RequestQueue_Init(&ctrl->request_queue);
    
    /* Initialise remote status frames to zero */
    for (uint8 i = 0U; i < NUM_ELEVATORS; i++) {
        uint8 *p = (uint8 *)&ctrl->remote_status[i];
        for (uint8 j = 0U; j < sizeof(SpiFrameFields_t); j++) {
            p[j] = 0U;
        }
        ctrl->last_remote_update[i] = 0U;
    }
    
    /* Initialize system state */
    ctrl->spi_comm_lost = FALSE;
    ctrl->system_mode = MODE_NORMAL;
    ctrl->emergency_stop_active = FALSE;
    ctrl->last_allocation_time = 0U;
    
    /* Initialize telemetry */
    ctrl->system_tick = 0U;
    ctrl->button_press_count = 0U;
}

/**
 * Main system update
 */
void ElevatorControl_Update(ElevatorControl_t *ctrl, volatile uint32 current_time) {
    if (ctrl == NULL) {
        return;
    }
    
    ctrl->system_tick = current_time;
    
    /* Check for SPI communication loss. Master watches Slave status; Slave watches Master commands. */
#if BOARD_IS_MASTER
    if ((ctrl->last_remote_update[ELEVATOR_B] != 0U) &&
        ((current_time - ctrl->last_remote_update[ELEVATOR_B]) > SPI_TIMEOUT_MS)) {
        if (!ctrl->spi_comm_lost) {
            ctrl->spi_comm_lost = TRUE;
            ctrl->system_mode = MODE_COMMUNICATION_LOST;
        }
    }
#else
    if ((ctrl->last_remote_update[ELEVATOR_A] != 0U) &&
        ((current_time - ctrl->last_remote_update[ELEVATOR_A]) > SPI_TIMEOUT_MS)) {
        if (!ctrl->spi_comm_lost) {
            ctrl->spi_comm_lost = TRUE;
            ctrl->system_mode = MODE_COMMUNICATION_LOST;
        }
    }
#endif
    
#if BOARD_IS_MASTER
    /* The master owns Elevator A locally. Elevator B is a live SPI mirror; do not simulate it locally. */
    ElevatorFSM_Update(&ctrl->elevators[ELEVATOR_A], current_time);

    if (current_time - ctrl->last_allocation_time >= ALLOCATION_PERIOD_MS) {
        ElevatorControl_AllocateTasks(ctrl);
        ctrl->last_allocation_time = current_time;
    }
#else
    /* The slave owns Elevator B locally. Elevator A is a live SPI mirror. */
    ElevatorFSM_Update(&ctrl->elevators[ELEVATOR_B], current_time);
#endif
}

/* Helper for absolute difference */
static int16 ElevatorControl_Abs(int16 value) {
    return (value < 0) ? -value : value;
}

/**
 * Score an elevator for a specific request. Lower score = better.
 * Returns -1 if the elevator should NOT be assigned this request.
 */
static int16 ElevatorControl_CalculateScore(const ElevatorFSM_t *fsm, uint8 target_floor, uint8 call_dir) {
    if (fsm == NULL) return -1;

    int16 dist = ElevatorControl_Abs((int16)fsm->current_floor - (int16)target_floor);

    if ((target_floor < 1U) || (target_floor > 4U)) {
        return -1;
    }

    /* Emergency/faulted elevators are not candidates. */
    if ((fsm->emergency_stop_active == TRUE) ||
        (fsm->state == ELEVATOR_EMERGENCY_STOP) ||
        (fsm->state == ELEVATOR_FAULT) ||
        (fsm->fault_code != FAULT_NONE)) {
        return -1;
    }

    /* Rule 1: Immediate - elevator is already there and idle. */
    if ((fsm->state == ELEVATOR_IDLE) && (fsm->current_floor == target_floor)) {
        return 0;
    }

    boolean is_moving = (fsm->state == ELEVATOR_MOVING_UP || fsm->state == ELEVATOR_MOVING_DOWN);

    /* Rule 2: Perfect match - moving toward the floor in the same requested direction. */
    if ((fsm->direction == DIRECTION_UP_ONLY) && (call_dir == REQUEST_DIR_UP) &&
        (fsm->current_floor < target_floor || (!is_moving && fsm->current_floor == target_floor))) {
        return (int16)(10 + dist);
    }

    if ((fsm->direction == DIRECTION_DOWN_ONLY) && (call_dir == REQUEST_DIR_DOWN) &&
        (fsm->current_floor > target_floor || (!is_moving && fsm->current_floor == target_floor))) {
        return (int16)(10 + dist);
    }

    /* Rule 3: Passed match - same direction but this car already passed the floor. */
    if ((fsm->direction == DIRECTION_UP_ONLY) && (call_dir == REQUEST_DIR_UP) &&
        (fsm->current_floor >= target_floor)) {
        return (int16)(100 + dist);
    }

    if ((fsm->direction == DIRECTION_DOWN_ONLY) && (call_dir == REQUEST_DIR_DOWN) &&
        (fsm->current_floor <= target_floor)) {
        return (int16)(100 + dist);
    }

    /* Rule 4: Opposite direction / moving away - forbidden until it finishes path. */
    if ((fsm->direction == DIRECTION_UP_ONLY) || (fsm->direction == DIRECTION_DOWN_ONLY)) {
        return -1;
    }

    /* Rule 5: no directional match exists, so use nearest idle elevator. */
    if (fsm->state == ELEVATOR_IDLE) {
        return (int16)(50 + dist);
    }

    /* Doors are almost idle but should lose to true idle elevators. */
    if ((fsm->state == ELEVATOR_DOORS_OPENING) ||
        (fsm->state == ELEVATOR_DOORS_OPEN) ||
        (fsm->state == ELEVATOR_DOORS_CLOSING)) {
        return (int16)(75 + dist);
    }

    return -1;
}

/**
 * Master: Run task allocation algorithm
 * Evaluates ALL pending requests and assigns them using the scoring logic.
 */
void ElevatorControl_AllocateTasks(ElevatorControl_t *ctrl) {
    if (ctrl == NULL) {
        return;
    }
    
    /* Handle communication fault: Master takes all calls */
    if (ctrl->spi_comm_lost) {
        for (uint8 i = 0; i < REQUEST_QUEUE_SIZE; i++) {
            Request_t *req = &ctrl->request_queue.queue[i];
            
            /* Claim pending calls and calls that were assigned to the Slave */
            if (req->state == REQUEST_PENDING || 
               (req->state == REQUEST_ASSIGNED && req->assigned_to == ELEVATOR_B)) {
                
                if (RequestQueue_Assign(&ctrl->request_queue, i, ELEVATOR_A) == TRUE) {
                    (void)ElevatorFSM_AddFloorRequest(&ctrl->elevators[ELEVATOR_A], req->floor, req->direction);
                }
            }
        }
        return;
    }
    
    /* Normal Operation: Evaluate each pending external request */
    for (uint8 i = 0; i < REQUEST_QUEUE_SIZE; i++) {
        Request_t *req = &ctrl->request_queue.queue[i];
        
        if (req->state != REQUEST_PENDING || req->type != REQUEST_TYPE_EXTERNAL) {
            continue; /* Skip non-pending or internal requests */
        }
        
        int16 scoreA = ElevatorControl_CalculateScore(&ctrl->elevators[ELEVATOR_A], req->floor, req->direction);
        int16 scoreB = ElevatorControl_CalculateScore(&ctrl->elevators[ELEVATOR_B], req->floor, req->direction);
        
        /* If BOTH return -1, neither can take it right now. Leave it pending. */
        if (scoreA < 0 && scoreB < 0) {
            continue;
        }
        
        uint8 assigned_elevator = 0xFFU;
        
        if (scoreA < 0) {
            assigned_elevator = ELEVATOR_B;
        } else if (scoreB < 0) {
            assigned_elevator = ELEVATOR_A;
        } else if (scoreA < scoreB) {
            assigned_elevator = ELEVATOR_A;
        } else if (scoreB < scoreA) {
            assigned_elevator = ELEVATOR_B;
        } else {
            /* Tie: assign to the elevator with fewer active requests */
            uint8 loadA = RequestQueue_GetAssignedCount(&ctrl->request_queue, ELEVATOR_A);
            uint8 loadB = RequestQueue_GetAssignedCount(&ctrl->request_queue, ELEVATOR_B);
            assigned_elevator = (loadA <= loadB) ? ELEVATOR_A : ELEVATOR_B;
        }
        
        if (assigned_elevator != 0xFFU) {
            if (RequestQueue_Assign(&ctrl->request_queue, i, assigned_elevator) == TRUE) {
                /* Command the local car directly; also update B's mirror so scoring sees it as busy. */
                (void)ElevatorFSM_AddFloorRequest(&ctrl->elevators[assigned_elevator], req->floor, req->direction);
            }
        }
    }
}

/**
 * Add floor request from internal cabin button
 */
boolean ElevatorControl_AddInternalRequest(ElevatorControl_t *ctrl, uint8 elevator_id, uint8 floor) {
    if (ctrl == NULL || elevator_id >= NUM_ELEVATORS || floor < 1U || floor > 4U) {
        return FALSE;
    }
    
    /* Add to elevator's FSM directly */
    return ElevatorFSM_AddFloorRequest(&ctrl->elevators[elevator_id], floor, REQUEST_DIR_BOTH);
}

/**
 * Add floor request from external hallway call
 */
boolean ElevatorControl_AddExternalRequest(ElevatorControl_t *ctrl, uint8 floor, uint8 direction) {
    if (ctrl == NULL || floor < 1U || floor > 4U) {
        return FALSE;
    }
    
    /* Add to request queue for task allocation */
    uint8 req_id = RequestQueue_Add(&ctrl->request_queue, floor, direction, REQUEST_TYPE_EXTERNAL);
    
    return (req_id != INVALID_REQUEST_ID);
}

/**
 * Handle emergency stop button press
 */
void ElevatorControl_EmergencyStop(ElevatorControl_t *ctrl) {
    if (ctrl == NULL) {
        return;
    }
    
    ctrl->emergency_stop_active = TRUE;
    
    /* Stop only the local elevator */
    uint8 local_elevator = (BOARD_IS_MASTER != 0U) ? ELEVATOR_A : ELEVATOR_B;
    ElevatorFSM_EmergencyStop(&ctrl->elevators[local_elevator]);
    
    /* Un-assign pending requests assigned to this elevator so the other can take them */
    for (uint8 i = 0U; i < REQUEST_QUEUE_SIZE; i++) {
        if (ctrl->request_queue.queue[i].state == REQUEST_ASSIGNED &&
            ctrl->request_queue.queue[i].type == REQUEST_TYPE_EXTERNAL &&
            ctrl->request_queue.queue[i].assigned_to == local_elevator) {
            ctrl->request_queue.queue[i].state = REQUEST_PENDING;
        }
    }
}

/**
 * Clear emergency stop condition
 */
void ElevatorControl_ClearEmergency(ElevatorControl_t *ctrl) {
    if (ctrl == NULL) {
        return;
    }
    
    ctrl->emergency_stop_active = FALSE;
    
    /* Clear emergency only from the local elevator */
    uint8 local_elevator = (BOARD_IS_MASTER != 0U) ? ELEVATOR_A : ELEVATOR_B;
    ElevatorFSM_ClearEmergency(&ctrl->elevators[local_elevator]);
}

/**
 * Update floor sensor input for an elevator
 */
void ElevatorControl_UpdateFloorSensor(ElevatorControl_t *ctrl, uint8 elevator_id, uint8 floor) {
    if (ctrl == NULL || elevator_id >= NUM_ELEVATORS || floor < 1U || floor > 4U) {
        return;
    }
    
    ElevatorFSM_UpdateFloor(&ctrl->elevators[elevator_id], floor);
}

/**
 * Handle incoming SPI packet from remote MCU
 */
void ElevatorControl_HandleRemotePacket(ElevatorControl_t *ctrl, uint8 elevator_id, const SpiFrameFields_t *frame) {
    if (ctrl == NULL || elevator_id >= NUM_ELEVATORS || frame == NULL) {
        return;
    }
    
    /* Store the validated frame and update comm health */
    ctrl->remote_status[elevator_id] = *frame;
    ctrl->last_remote_update[elevator_id] = ctrl->system_tick;
    ctrl->spi_comm_lost = FALSE;
    
    /* Update remote elevator FSM with received data */
    ElevatorFSM_HandleRemoteStatus(&ctrl->elevators[elevator_id], frame);
}

/**
 * Get status packet to send to remote MCU
 */
void ElevatorControl_GetStatusPacket(ElevatorControl_t *ctrl, uint8 elevator_id, SpiFrameFields_t *frame) {
    if (ctrl == NULL || elevator_id >= NUM_ELEVATORS || frame == NULL) {
        return;
    }
    
    ElevatorFSM_GenerateStatusPacket(&ctrl->elevators[elevator_id], frame);
}

/**
 * Check if communication with remote MCU is lost
 */
boolean ElevatorControl_IsCommLost(const ElevatorControl_t *ctrl) {
    if (ctrl == NULL) {
        return FALSE;
    }
    return (ctrl->spi_comm_lost == TRUE);
}

/**
 * Get elevator FSM instance
 */
ElevatorFSM_t* ElevatorControl_GetElevator(ElevatorControl_t *ctrl, uint8 elevator_id) {
    if (ctrl == NULL || elevator_id >= NUM_ELEVATORS) {
        return NULL;
    }
    
    return &ctrl->elevators[elevator_id];
}

/**
 * Get system mode
 */
uint8 ElevatorControl_GetSystemMode(const ElevatorControl_t *ctrl) {
    if (ctrl == NULL) {
        return MODE_NORMAL;
    }
    return ctrl->system_mode;
}

/**
 * Get request queue
 */
RequestQueue_t* ElevatorControl_GetRequestQueue(ElevatorControl_t *ctrl) {
    if (ctrl == NULL) {
        return NULL;
    }
    return &ctrl->request_queue;
}

/**
 * Distance between two floors
 */
uint8 ElevatorControl_GetDistance(uint8 floor1, uint8 floor2) {
    if (floor1 > floor2) {
        return floor1 - floor2;
    } else {
        return floor2 - floor1;
    }
}

/**
 * Check if elevator is at floor and idle
 */
boolean ElevatorControl_IsAtFloorIdle(const ElevatorFSM_t *fsm, uint8 floor) {
    if (fsm == NULL || floor < 1U || floor > 4U) {
        return FALSE;
    }
    
    return (fsm->current_floor == floor && ElevatorFSM_IsIdle(fsm));
}

/**
 * Check if elevator is moving towards floor in given direction
 */
boolean ElevatorControl_IsMovingTowards(const ElevatorFSM_t *fsm, uint8 floor, uint8 direction) {
    if (fsm == NULL || floor < 1U || floor > 4U) {
        return FALSE;
    }
    
    if (!ElevatorFSM_IsMoving(fsm)) {
        return FALSE;
    }
    
    /* Check if moving in same direction towards floor */
    if (direction == REQUEST_DIR_UP) {
        return (fsm->direction == DIRECTION_UP_ONLY && floor > fsm->current_floor);
    } else if (direction == REQUEST_DIR_DOWN) {
        return (fsm->direction == DIRECTION_DOWN_ONLY && floor < fsm->current_floor);
    }
    
    return FALSE;
}

/**
 * Check if elevator has passed floor while moving in direction
 */
boolean ElevatorControl_HasPassed(const ElevatorFSM_t *fsm, uint8 floor, uint8 direction) {
    if (fsm == NULL || floor < 1U || floor > 4U) {
        return FALSE;
    }
    
    if (!ElevatorFSM_IsMoving(fsm)) {
        return FALSE;
    }
    
    /* Check if moved past floor in same direction */
    if (direction == REQUEST_DIR_UP) {
        return (fsm->direction == DIRECTION_UP_ONLY && floor < fsm->current_floor);
    } else if (direction == REQUEST_DIR_DOWN) {
        return (fsm->direction == DIRECTION_DOWN_ONLY && floor > fsm->current_floor);
    }
    
    return FALSE;
}

/**
 * Check if elevator is moving away from floor
 */
boolean ElevatorControl_IsMovingAway(const ElevatorFSM_t *fsm, uint8 floor) {
    if (fsm == NULL || floor < 1U || floor > 4U) {
        return FALSE;
    }
    
    if (!ElevatorFSM_IsMoving(fsm)) {
        return FALSE;
    }
    
    /* Moving away if moving in direction opposite to floor */
    if (fsm->direction == DIRECTION_UP_ONLY && floor < fsm->current_floor) {
        return TRUE;
    }
    if (fsm->direction == DIRECTION_DOWN_ONLY && floor > fsm->current_floor) {
        return TRUE;
    }
    
    return FALSE;
}

/**
 * Find nearest idle elevator to a floor
 */
uint8 ElevatorControl_FindNearestIdle(const ElevatorControl_t *ctrl, uint8 floor) {
    if (ctrl == NULL || floor < 1U || floor > 4U) {
        return 0xFFU;
    }
    
    uint8 nearest = 0xFFU;
    uint8 min_distance = 0xFFU;
    
    for (uint8 i = 0U; i < NUM_ELEVATORS; i++) {
        if (ElevatorFSM_IsIdle(&ctrl->elevators[i])) {
            uint8 distance = ElevatorControl_GetDistance(ctrl->elevators[i].current_floor, floor);
            if (distance < min_distance) {
                min_distance = distance;
                nearest = i;
            }
        }
    }
    
    return nearest;
}

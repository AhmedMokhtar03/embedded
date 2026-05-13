/**
 * request_queue.h
 *
 * Request Queue Management
 * Manages floor requests (internal cabin buttons and external hallway calls)
 * Supports the Master MCU's task allocation algorithm
 *
 * Created on: 2026-05-12
 * Author    : Embedded Systems Team
 */

#ifndef REQUEST_QUEUE_H
#define REQUEST_QUEUE_H

#include "Std_Types.h"

/* ========== Request Queue Constants ========== */
#define REQUEST_QUEUE_SIZE    16U
#define MAX_FLOORS            4U
#define INVALID_REQUEST_ID    0xFFU

/* ========== Request Types ========== */
#define REQUEST_TYPE_INTERNAL  0x00U   /* Cabin button (elevator specific) */
#define REQUEST_TYPE_EXTERNAL  0x01U   /* Hallway call (Master dispatches) */

/* ========== Request Direction ========== */
#define REQUEST_DIR_UP   0x01U
#define REQUEST_DIR_DOWN 0x02U
#define REQUEST_DIR_BOTH 0x03U

/* ========== Request States ========== */
#define REQUEST_PENDING    0x00U
#define REQUEST_ASSIGNED   0x01U
#define REQUEST_COMPLETED  0x02U
#define REQUEST_CANCELLED  0x03U

/* ========== Request Structure ========== */
typedef struct {
    uint8 floor;           /* Target floor (1-4) */
    uint8 direction;       /* Direction: UP / DOWN / BOTH */
    uint8 type;            /* Internal or External request */
    uint8 state;           /* Pending / Assigned / Completed / Cancelled */
    uint8 assigned_to;     /* Elevator ID (0=None, 1=ElevatorA, 2=ElevatorB) */
    volatile uint32 timestamp; /* Timestamp when request was added */
} Request_t;

/* ========== Request Queue Structure ========== */
typedef struct {
    Request_t queue[REQUEST_QUEUE_SIZE];
    uint8 head;
    uint8 tail;
    uint8 count;
} RequestQueue_t;

/* ========== Function Prototypes ========== */

/**
 * Initialize the request queue
 * @param queue Pointer to request queue structure
 */
void RequestQueue_Init(RequestQueue_t *queue);

/**
 * Add a new request to the queue
 * @param queue Pointer to request queue
 * @param floor Target floor (1-4)
 * @param direction Direction (UP / DOWN / BOTH)
 * @param type Request type (INTERNAL / EXTERNAL)
 * @return Request ID if successful, INVALID_REQUEST_ID if queue full
 */
uint8 RequestQueue_Add(RequestQueue_t *queue, uint8 floor, uint8 direction, uint8 type);

/**
 * Remove a request from the queue by ID
 * @param queue Pointer to request queue
 * @param request_id ID of request to remove
 * @return TRUE if removed, FALSE if not found
 */
boolean RequestQueue_Remove(RequestQueue_t *queue, uint8 request_id);

/**
 * Get request by ID
 * @param queue Pointer to request queue
 * @param request_id Request ID
 * @return Pointer to request if found, NULL otherwise
 */
Request_t* RequestQueue_Get(RequestQueue_t *queue, uint8 request_id);

/**
 * Mark request as assigned to an elevator
 * @param queue Pointer to request queue
 * @param request_id Request ID
 * @param elevator_id Elevator ID (1 or 2)
 * @return TRUE if successful, FALSE if not found
 */
boolean RequestQueue_Assign(RequestQueue_t *queue, uint8 request_id, uint8 elevator_id);

/**
 * Mark request as completed
 * @param queue Pointer to request queue
 * @param request_id Request ID
 * @return TRUE if successful, FALSE if not found
 */
boolean RequestQueue_Complete(RequestQueue_t *queue, uint8 request_id);

/**
 * Get count of pending requests
 * @param queue Pointer to request queue
 * @return Number of pending requests
 */
uint8 RequestQueue_GetPendingCount(const RequestQueue_t *queue);

/**
 * Get count of requests assigned to specific elevator
 * @param queue Pointer to request queue
 * @param elevator_id Elevator ID
 * @return Number of assigned requests
 */
uint8 RequestQueue_GetAssignedCount(const RequestQueue_t *queue, uint8 elevator_id);

/**
 * Get oldest pending request
 * @param queue Pointer to request queue
 * @return Pointer to oldest pending request, NULL if none
 */
Request_t* RequestQueue_GetOldestPending(RequestQueue_t *queue);

/**
 * Get pending request for specific floor and direction
 * @param queue Pointer to request queue
 * @param floor Target floor
 * @param direction Direction
 * @return Pointer to request if found, NULL otherwise
 */
Request_t* RequestQueue_GetPendingByFloorDir(RequestQueue_t *queue, uint8 floor, uint8 direction);

/**
 * Clear all requests (emergency stop)
 * @param queue Pointer to request queue
 */
void RequestQueue_Clear(RequestQueue_t *queue);

/**
 * Get queue status (for debugging)
 * @param queue Pointer to request queue
 * @return TRUE if queue is full, FALSE otherwise
 */
boolean RequestQueue_IsFull(const RequestQueue_t *queue);

/**
 * Get queue status (for debugging)
 * @param queue Pointer to request queue
 * @return TRUE if queue is empty, FALSE otherwise
 */
boolean RequestQueue_IsEmpty(const RequestQueue_t *queue);

#endif /* REQUEST_QUEUE_H */

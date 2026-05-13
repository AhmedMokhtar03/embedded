/**
 * request_queue.c
 *
 * Request Queue Implementation
 * Manages floor requests in FIFO queue
 */

#include "request_queue.h"

extern volatile uint32 system_tick;

/**
 * Initialize the request queue
 */
void RequestQueue_Init(RequestQueue_t *queue) {
    if (queue != NULL) {
        queue->head = 0U;
        queue->tail = 0U;
        queue->count = 0U;
        
        /* Clear all requests */
        for (uint8 i = 0U; i < REQUEST_QUEUE_SIZE; i++) {
            queue->queue[i].floor = 0U;
            queue->queue[i].direction = 0U;
            queue->queue[i].type = 0U;
            queue->queue[i].state = REQUEST_PENDING;
            queue->queue[i].assigned_to = 0U;
            queue->queue[i].timestamp = 0U;
        }
    }
}

/**
 * Add a new request to the queue
 */
uint8 RequestQueue_Add(RequestQueue_t *queue, uint8 floor, uint8 direction, uint8 type) {
    uint8 index;
    uint8 i;

    if (queue == NULL) {
        return INVALID_REQUEST_ID;
    }

    if ((floor < 1U) || (floor > MAX_FLOORS)) {
        return INVALID_REQUEST_ID;
    }

    /* Avoid duplicate live requests for the same floor/direction/type. */
    for (i = 0U; i < REQUEST_QUEUE_SIZE; i++) {
        Request_t *r = &queue->queue[i];
        if (((r->state == REQUEST_PENDING) || (r->state == REQUEST_ASSIGNED)) &&
            (r->floor == floor) &&
            (r->direction == direction) &&
            (r->type == type)) {
            return i;
        }
    }

    /* Reuse completed/cancelled slots. Do not let count grow forever. */
    index = INVALID_REQUEST_ID;
    for (i = 0U; i < REQUEST_QUEUE_SIZE; i++) {
        uint8 candidate = (uint8)((queue->tail + i) % REQUEST_QUEUE_SIZE);
        if ((queue->queue[candidate].state == REQUEST_COMPLETED) ||
            (queue->queue[candidate].state == REQUEST_CANCELLED) ||
            (queue->queue[candidate].floor == 0U)) {
            index = candidate;
            break;
        }
    }

    if (index == INVALID_REQUEST_ID) {
        return INVALID_REQUEST_ID;
    }

    queue->queue[index].floor = floor;
    queue->queue[index].direction = direction;
    queue->queue[index].type = type;
    queue->queue[index].state = REQUEST_PENDING;
    queue->queue[index].assigned_to = 0xFFU;
    queue->queue[index].timestamp = system_tick;

    queue->tail = (uint8)((index + 1U) % REQUEST_QUEUE_SIZE);

    if (queue->count < REQUEST_QUEUE_SIZE) {
        queue->count++;
    }

    return index;
}

/**
 * Remove a request from the queue by ID
 */
boolean RequestQueue_Remove(RequestQueue_t *queue, uint8 request_id) {
    if (queue == NULL || queue->count == 0U || request_id >= REQUEST_QUEUE_SIZE) {
        return FALSE;
    }
    
    /* Mark as cancelled rather than physically removing */
    if ((queue->queue[request_id].state == REQUEST_PENDING) ||
        (queue->queue[request_id].state == REQUEST_ASSIGNED)) {
        if (queue->count > 0U) { queue->count--; }
    }
    queue->queue[request_id].state = REQUEST_CANCELLED;

    return TRUE;
}

/**
 * Get request by ID
 */
Request_t* RequestQueue_Get(RequestQueue_t *queue, uint8 request_id) {
    if (queue == NULL || request_id >= REQUEST_QUEUE_SIZE) {
        return NULL;
    }
    
    return &queue->queue[request_id];
}

/**
 * Mark request as assigned to an elevator
 */
boolean RequestQueue_Assign(RequestQueue_t *queue, uint8 request_id, uint8 elevator_id) {
    if (queue == NULL || request_id >= REQUEST_QUEUE_SIZE) {
        return FALSE;
    }
    
    if (queue->queue[request_id].state == REQUEST_PENDING) {
        queue->queue[request_id].state = REQUEST_ASSIGNED;
        queue->queue[request_id].assigned_to = elevator_id;
        return TRUE;
    }
    
    return FALSE;
}

/**
 * Mark request as completed
 */
boolean RequestQueue_Complete(RequestQueue_t *queue, uint8 request_id) {
    if (queue == NULL || request_id >= REQUEST_QUEUE_SIZE) {
        return FALSE;
    }
    
    if (queue->queue[request_id].state == REQUEST_ASSIGNED) {
        queue->queue[request_id].state = REQUEST_COMPLETED;
        if (queue->count > 0U) { queue->count--; }
        return TRUE;
    }
    
    return FALSE;
}

/**
 * Get count of pending requests
 */
uint8 RequestQueue_GetPendingCount(const RequestQueue_t *queue) {
    if (queue == NULL) {
        return 0U;
    }
    
    uint8 count = 0U;
    for (uint8 i = 0U; i < REQUEST_QUEUE_SIZE; i++) {
        if (queue->queue[i].state == REQUEST_PENDING) {
            count++;
        }
    }
    
    return count;
}

/**
 * Get count of requests assigned to specific elevator
 */
uint8 RequestQueue_GetAssignedCount(const RequestQueue_t *queue, uint8 elevator_id) {
    if (queue == NULL) {
        return 0U;
    }
    
    uint8 count = 0U;
    for (uint8 i = 0U; i < REQUEST_QUEUE_SIZE; i++) {
        if (queue->queue[i].state == REQUEST_ASSIGNED &&
            queue->queue[i].assigned_to == elevator_id) {
            count++;
        }
    }
    
    return count;
}

/**
 * Get oldest pending request
 */
Request_t* RequestQueue_GetOldestPending(RequestQueue_t *queue) {
    if (queue == NULL || queue->count == 0U) {
        return NULL;
    }
    
    for (uint8 i = 0U; i < REQUEST_QUEUE_SIZE; i++) {
        if (queue->queue[i].state == REQUEST_PENDING) {
            return &queue->queue[i];
        }
    }
    
    return NULL;
}

/**
 * Get pending request for specific floor and direction
 */
Request_t* RequestQueue_GetPendingByFloorDir(RequestQueue_t *queue, uint8 floor, uint8 direction) {
    if (queue == NULL) {
        return NULL;
    }
    
    for (uint8 i = 0U; i < REQUEST_QUEUE_SIZE; i++) {
        if (queue->queue[i].state == REQUEST_PENDING &&
            queue->queue[i].floor == floor &&
            (queue->queue[i].direction == direction || queue->queue[i].direction == REQUEST_DIR_BOTH)) {
            return &queue->queue[i];
        }
    }
    
    return NULL;
}

/**
 * Clear all requests (emergency stop)
 */
void RequestQueue_Clear(RequestQueue_t *queue) {
    if (queue != NULL) {
        queue->head = 0U;
        queue->tail = 0U;
        queue->count = 0U;
        
        for (uint8 i = 0U; i < REQUEST_QUEUE_SIZE; i++) {
            queue->queue[i].state = REQUEST_CANCELLED;
        }
    }
}

/**
 * Get queue status - check if full
 */
boolean RequestQueue_IsFull(const RequestQueue_t *queue) {
    if (queue == NULL) {
        return FALSE;
    }
    
    for (uint8 i = 0U; i < REQUEST_QUEUE_SIZE; i++) {
        if ((queue->queue[i].state == REQUEST_COMPLETED) ||
            (queue->queue[i].state == REQUEST_CANCELLED) ||
            (queue->queue[i].floor == 0U)) {
            return FALSE;
        }
    }

    return TRUE;
}

/**
 * Get queue status - check if empty
 */
boolean RequestQueue_IsEmpty(const RequestQueue_t *queue) {
    if (queue == NULL) {
        return TRUE;
    }
    
    return (queue->count == 0U);
}

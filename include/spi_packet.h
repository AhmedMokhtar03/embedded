/**
 * spi_packet.h
 *
 *  Created on: 2026
 *  Author    : Embedded Systems Team
 *
 *  Fixed-length 8-byte SPI IPC frame for the dual-elevator system.
 *  Defines the wire format, logical field structure, and pack/unpack API.
 *
 *  Frame layout (8 bytes):
 *  ┌───────┬──────────────┬──────────────┬──────────────┬──────────────┬───────┬──────────┬──────────┐
 *  │ [0]   │ [1]          │ [2]          │ [3]          │ [4]          │ [5]   │ [6]      │ [7]      │
 *  │Header │State(4b)     │Dir(4b)       │AssignedCalls │HallCalls     │Flags  │SeqCount  │Checksum  │
 *  │ 0xA5  │Floor(4b)     │CabinReq(4b)  │              │              │       │          │XOR[0..6] │
 *  └───────┴──────────────┴──────────────┴──────────────┴──────────────┴───────┴──────────┴──────────┘
 */

#ifndef SPI_PACKET_H
#define SPI_PACKET_H

#include "Std_Types.h"

/* ========== Frame Constants ========== */
#define SPI_FRAME_SIZE      8U
#define SPI_FRAME_HEADER    0xA5U

/* ========== Direction Encoding ========== */
#define SPI_DIR_NONE        0U
#define SPI_DIR_UP          1U
#define SPI_DIR_DOWN        2U

/* ========== Elevator State Encoding (fits in 4 bits) ========== */
#define SPI_STATE_IDLE          0U
#define SPI_STATE_MOVING_UP     1U
#define SPI_STATE_MOVING_DOWN   2U
#define SPI_STATE_DOORS_OPEN    3U
#define SPI_STATE_DOOR_CLOSING  4U
#define SPI_STATE_EMERGENCY     5U
#define SPI_STATE_INDEPENDENT   6U   /* Slave in comm-fault degraded mode */

/* ========== Hall Call Bitmask (6 calls → 6 bits) ========== */
/*  Bit 0 = UP Floor 1    Bit 3 = DOWN Floor 3
 *  Bit 1 = DOWN Floor 2  Bit 4 = UP Floor 3
 *  Bit 2 = UP Floor 2    Bit 5 = DOWN Floor 4  */
#define HALL_UP_FL1     (1U << 0)
#define HALL_DOWN_FL2   (1U << 1)
#define HALL_UP_FL2     (1U << 2)
#define HALL_DOWN_FL3   (1U << 3)
#define HALL_UP_FL3     (1U << 4)
#define HALL_DOWN_FL4   (1U << 5)

/* ========== Status Flag Bits (byte 5) ========== */
#define SPI_FLAG_EMERGENCY      (1U << 0)
#define SPI_FLAG_COMM_FAULT     (1U << 1)
#define SPI_FLAG_DOOR_OPEN      (1U << 2)

/* ========== Logical Frame Fields (unpacked) ========== */
/**
 * Decoded view of a single SPI frame.
 * Use SpiFrame_Pack() to encode to wire bytes,
 * and SpiFrame_Unpack() to decode received bytes.
 */
typedef struct {
    uint8 elevatorState;     /* SPI_STATE_*  value            */
    uint8 currentFloor;      /* 1 – 4                         */
    uint8 direction;         /* SPI_DIR_*                     */
    uint8 cabinRequests;     /* Bitmask: bit0=F1 .. bit3=F4   */
    uint8 assignedCalls;     /* Hall calls assigned to this elevator */
    uint8 hallCalls;         /* Hall calls for remote elevator (master → slave) */
    uint8 statusFlags;       /* SPI_FLAG_* bitmask            */
    uint8 sequenceNum;       /* Rolling counter (freshness)   */
} SpiFrameFields_t;

/* ========== API ========== */

/**
 * @brief  Compute XOR checksum over buf[0..len-1].
 */
uint8 SpiFrame_CalcChecksum(const uint8 *buf, uint8 len);

/**
 * @brief  Pack logical frame fields into an 8-byte wire buffer.
 * @param  fields  Source logical fields
 * @param  buf     Destination byte array (must be >= SPI_FRAME_SIZE)
 */
void SpiFrame_Pack(const SpiFrameFields_t *fields, uint8 *buf);

/**
 * @brief  Unpack and validate an 8-byte wire buffer into logical fields.
 * @param  buf     Source byte array (SPI_FRAME_SIZE bytes)
 * @param  fields  Destination logical fields
 * @return TRUE if header and checksum are valid, FALSE otherwise.
 */
boolean SpiFrame_Unpack(const uint8 *buf, SpiFrameFields_t *fields);

#endif /* SPI_PACKET_H */

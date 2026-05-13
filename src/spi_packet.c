/**
 * spi_packet.c
 *
 *  Created on: 2026
 *  Author    : Embedded Systems Team
 *
 *  SPI IPC frame encode / decode / checksum implementation.
 *
 *  Byte 1 packs FSM state (upper nibble) and current floor (lower nibble).
 *  Byte 2 packs direction (upper nibble) and cabin request bitmask (lower nibble).
 *  This nibble encoding allows 8 logical fields to fit in the 8-byte frame
 *  while preserving two full bytes for hall-call bitmasks.
 */

#include "spi_packet.h"

/* ================================================================== */
/*  SpiFrame_CalcChecksum                                              */
/* ================================================================== */
uint8 SpiFrame_CalcChecksum(const uint8 *buf, uint8 len) {
    uint8 cs = 0U;
    uint8 i;
    for (i = 0U; i < len; i++) {
        cs ^= buf[i];
    }
    return cs;
}

/* ================================================================== */
/*  SpiFrame_Pack                                                      */
/* ================================================================== */
void SpiFrame_Pack(const SpiFrameFields_t *fields, uint8 *buf) {
    /* Byte 0: Synchronisation header */
    buf[0] = SPI_FRAME_HEADER;

    /* Byte 1: FSM state [7:4] | current floor [3:0] */
    buf[1] = (uint8)((fields->elevatorState << 4U) | (fields->currentFloor & 0x0FU));

    /* Byte 2: Direction [7:4] | cabin request bitmask [3:0] */
    buf[2] = (uint8)((fields->direction << 4U) | (fields->cabinRequests & 0x0FU));

    /* Byte 3: Hall calls assigned to this elevator */
    buf[3] = fields->assignedCalls;

    /* Byte 4: Hall calls to forward to remote elevator (master → slave) */
    buf[4] = fields->hallCalls;

    /* Byte 5: Status flags (emergency, comm-fault, door-open) */
    buf[5] = fields->statusFlags;

    /* Byte 6: Sequence number for freshness detection */
    buf[6] = fields->sequenceNum;

    /* Byte 7: XOR checksum over bytes 0-6 */
    buf[7] = SpiFrame_CalcChecksum(buf, (uint8)(SPI_FRAME_SIZE - 1U));
}

/* ================================================================== */
/*  SpiFrame_Unpack                                                    */
/* ================================================================== */
boolean SpiFrame_Unpack(const uint8 *buf, SpiFrameFields_t *fields) {
    /* Validate header byte */
    if (buf[0] != SPI_FRAME_HEADER) {
        return FALSE;
    }

    /* Validate XOR checksum */
    uint8 expected = SpiFrame_CalcChecksum(buf, (uint8)(SPI_FRAME_SIZE - 1U));
    if (buf[7] != expected) {
        return FALSE;
    }

    /* Decode byte 1: state (upper nibble) + floor (lower nibble) */
    fields->elevatorState  = (buf[1] >> 4U) & 0x0FU;
    fields->currentFloor   =  buf[1]         & 0x0FU;

    /* Decode byte 2: direction (upper nibble) + cabin requests (lower nibble) */
    fields->direction      = (buf[2] >> 4U) & 0x0FU;
    fields->cabinRequests  =  buf[2]         & 0x0FU;

    /* Bytes 3-6: direct copy */
    fields->assignedCalls  = buf[3];
    fields->hallCalls      = buf[4];
    fields->statusFlags    = buf[5];
    fields->sequenceNum    = buf[6];

    return TRUE;
}

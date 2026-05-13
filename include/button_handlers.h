#ifndef BUTTON_HANDLERS_H
#define BUTTON_HANDLERS_H

#include "Std_Types.h"
#include "elevator_control.h"

void ButtonHandlers_SetControlContext(ElevatorControl_t *ctrl);
void ButtonHandlers_Init(void);
void ButtonHandlers_PollCabin(ElevatorControl_t *ctrl, uint32 current_time);
void ButtonHandlers_ProcessCabinExti(uint8 floor);
void ButtonHandlers_ProcessHallwayExti(uint8 hall_index);
void ButtonHandlers_ProcessFloorSensorExti(uint8 floor);
void ButtonHandlers_ProcessEmergencyExti(void);

#endif /* BUTTON_HANDLERS_H */

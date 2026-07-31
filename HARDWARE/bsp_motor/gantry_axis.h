#ifndef GANTRY_AXIS_H
#define GANTRY_AXIS_H

#include "main.h"
#include <stdbool.h>

#define GANTRY_AXIS_MIN_PULSE_HZ 10U
#define GANTRY_AXIS_MAX_PULSE_HZ 10000U
#define GANTRY_AXIS_HOME_PULSE_HZ 500U
#define GANTRY_AXIS_DEFAULT_Z_MAX_DESCENT_PULSES 100U

typedef enum
{
    GANTRY_AXIS_X = 0U,
    GANTRY_AXIS_Y,
    GANTRY_AXIS_Z,
    GANTRY_AXIS_COUNT
} GantryAxis_t;

typedef enum
{
    GANTRY_DIRECTION_TOWARD_MOTOR = 0U,
    GANTRY_DIRECTION_AWAY_FROM_MOTOR,
    GANTRY_DIRECTION_UP,
    GANTRY_DIRECTION_DOWN
} GantryDirection_t;

typedef enum
{
    GANTRY_AXIS_OK = 0U,
    GANTRY_AXIS_ERROR_INVALID_AXIS,
    GANTRY_AXIS_ERROR_INVALID_DIRECTION,
    GANTRY_AXIS_ERROR_INVALID_SPEED,
    GANTRY_AXIS_ERROR_SPEED_DISABLED,
    GANTRY_AXIS_ERROR_Z_LOWER_LIMIT,
    GANTRY_AXIS_ERROR_Z_NOT_REFERENCED,
    GANTRY_AXIS_ERROR_Z_DEPTH_LIMIT,
    GANTRY_AXIS_ERROR_HOME_NOT_SUPPORTED,
    GANTRY_AXIS_ERROR_HOME_SWITCH_TRIGGERED,
    GANTRY_AXIS_ERROR_HOME_TIMEOUT
} GantryAxisResult_t;

void GantryAxis_Init(void);
GantryAxisResult_t GantryAxis_SetSpeed(GantryAxis_t axis, uint32_t pulse_hz);
GantryAxisResult_t GantryAxis_SetXSpeed(uint32_t pulse_hz);
GantryAxisResult_t GantryAxis_SetYSpeed(uint32_t pulse_hz);
GantryAxisResult_t GantryAxis_SetZSpeed(uint32_t pulse_hz);
uint32_t GantryAxis_GetSpeed(GantryAxis_t axis);
GantryAxisResult_t GantryAxis_SetDirection(GantryAxis_t axis,
                                           GantryDirection_t direction);
GantryAxisResult_t GantryAxis_Move(GantryAxis_t axis, uint32_t pulse_count);
void GantryAxis_Stop(GantryAxis_t axis);
void GantryAxis_StopAll(void);
bool GantryAxis_IsRunning(GantryAxis_t axis);
bool GantryAxis_IsHomeSwitchTriggered(GantryAxis_t axis);
bool GantryAxis_IsHomed(GantryAxis_t axis);
uint32_t GantryAxis_GetXPositionPulses(void);
uint32_t GantryAxis_GetYPositionPulses(void);
uint32_t GantryAxis_GetZPositionPulses(void);
void GantryAxis_SetZSafeReference(void);
GantryAxisResult_t GantryAxis_SetZReferencedPosition(
    uint32_t position_pulses);
GantryAxisResult_t GantryAxis_LiftZToSafeReference(uint32_t pulse_count);
bool GantryAxis_IsZReferenced(void);
void GantryAxis_SetZMaxDescentPulses(uint32_t max_descent_pulses);
uint32_t GantryAxis_GetZMaxDescentPulses(void);
bool GantryAxis_IsZLowerLimitReached(void);
GantryAxisResult_t GantryAxis_Home(GantryAxis_t axis,
                                   uint32_t max_pulse_count);
GantryAxisResult_t GantryAxis_BeginHome(GantryAxis_t axis);
GantryAxisResult_t GantryAxis_HomeChunk(GantryAxis_t axis,
                                        uint32_t pulse_count,
                                        bool *complete);
void GantryAxis_CancelHome(GantryAxis_t axis);
GantryAxisResult_t GantryAxis_HomeX(uint32_t max_pulse_count);
GantryAxisResult_t GantryAxis_HomeY(uint32_t max_pulse_count);
GantryAxisResult_t GantryAxis_MoveXTowardMotor(uint32_t pulse_count);
GantryAxisResult_t GantryAxis_MoveXAwayFromMotor(uint32_t pulse_count);
GantryAxisResult_t GantryAxis_MoveYTowardMotor(uint32_t pulse_count);
GantryAxisResult_t GantryAxis_MoveYAwayFromMotor(uint32_t pulse_count);
GantryAxisResult_t GantryAxis_MoveZUp(uint32_t pulse_count);
GantryAxisResult_t GantryAxis_MoveZDown(uint32_t pulse_count);

#endif /* GANTRY_AXIS_H */

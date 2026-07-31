#include "gantry_axis.h"
#include "bsp_stepper_motor.h"

#define GANTRY_AXIS_HOME_DEBOUNCE_SAMPLE_COUNT 5U
#define GANTRY_AXIS_HOME_DEBOUNCE_INTERVAL_MS 1U

typedef struct
{
    uint32_t pulse_hz;
    GantryDirection_t direction;
    volatile bool is_running;
} GantryAxisState_t;

static GantryAxisState_t gantry_axis_state[GANTRY_AXIS_COUNT];
static uint32_t gantry_xy_position_pulses[2U];
static bool gantry_xy_is_homed[2U];
static bool gantry_xy_home_active[2U];
static uint32_t gantry_xy_home_previous_speed[2U];
static uint32_t gantry_z_position_pulses;
static uint32_t gantry_z_max_descent_pulses;
static bool gantry_z_referenced;

static bool GantryAxis_IsValidAxis(GantryAxis_t axis)
{
    return ((uint32_t)axis < (uint32_t)GANTRY_AXIS_COUNT);
}

static bool GantryAxis_IsXYAxis(GantryAxis_t axis)
{
    return ((axis == GANTRY_AXIS_X) || (axis == GANTRY_AXIS_Y));
}

static bool GantryAxis_IsHomeSwitchRawTriggered(GantryAxis_t axis)
{
    GPIO_PinState pin_state;

    switch (axis)
    {
        case GANTRY_AXIS_X:
            pin_state = HAL_GPIO_ReadPin(Return_ZeroX_GPIO_Port,
                                         Return_ZeroX_Pin);
            break;

        case GANTRY_AXIS_Y:
            pin_state = HAL_GPIO_ReadPin(Return_ZeroY_GPIO_Port,
                                         Return_ZeroY_Pin);
            break;

        default:
            return false;
    }

    return (pin_state == GPIO_PIN_RESET);
}

bool GantryAxis_IsHomeSwitchTriggered(GantryAxis_t axis)
{
    uint32_t sample_index;

    for (sample_index = 0U;
         sample_index < GANTRY_AXIS_HOME_DEBOUNCE_SAMPLE_COUNT;
         ++sample_index)
    {
        if (!GantryAxis_IsHomeSwitchRawTriggered(axis))
        {
            return false;
        }

        if ((sample_index + 1U) < GANTRY_AXIS_HOME_DEBOUNCE_SAMPLE_COUNT)
        {
            HAL_Delay(GANTRY_AXIS_HOME_DEBOUNCE_INTERVAL_MS);
        }
    }

    return true;
}

static void GantryAxis_SetXYHomeReached(GantryAxis_t axis)
{
    if (GantryAxis_IsXYAxis(axis))
    {
        gantry_xy_position_pulses[(uint32_t)axis] = 0U;
        gantry_xy_is_homed[(uint32_t)axis] = true;
    }
}

static void GantryAxis_WritePulseLow(GantryAxis_t axis)
{
    switch (axis)
    {
        case GANTRY_AXIS_X:
            BSP_StepperMotor_WritePair(BSP_STEPPER_MOTOR_1,
                                       BSP_STEPPER_MOTOR_2,
                                       GPIO_PIN_RESET);
            break;

        case GANTRY_AXIS_Y:
            BSP_StepperMotor_Write(BSP_STEPPER_MOTOR_3, GPIO_PIN_RESET);
            break;

        case GANTRY_AXIS_Z:
            BSP_StepperMotor_Write(BSP_STEPPER_MOTOR_4, GPIO_PIN_RESET);
            break;

        default:
            break;
    }
}

static void GantryAxis_OutputPulse(GantryAxis_t axis, uint32_t half_period_us)
{
    switch (axis)
    {
        case GANTRY_AXIS_X:
            BSP_StepperMotor_PulsePair(BSP_STEPPER_MOTOR_1,
                                       BSP_STEPPER_MOTOR_2,
                                       half_period_us);
            break;

        case GANTRY_AXIS_Y:
            BSP_StepperMotor_Pulse(BSP_STEPPER_MOTOR_3, half_period_us);
            break;

        case GANTRY_AXIS_Z:
            BSP_StepperMotor_Pulse(BSP_STEPPER_MOTOR_4, half_period_us);
            break;

        default:
            break;
    }
}

static void GantryAxis_UpdateZPosition(void)
{
    if ((gantry_axis_state[GANTRY_AXIS_Z].direction ==
         GANTRY_DIRECTION_DOWN) &&
        (gantry_z_position_pulses < gantry_z_max_descent_pulses))
    {
        ++gantry_z_position_pulses;
    }
    else if ((gantry_axis_state[GANTRY_AXIS_Z].direction ==
              GANTRY_DIRECTION_UP) &&
             (gantry_z_position_pulses > 0U))
    {
        --gantry_z_position_pulses;
    }
}

static void GantryAxis_UpdateXYPosition(GantryAxis_t axis)
{
    uint32_t *position;

    if (!GantryAxis_IsXYAxis(axis) ||
        !gantry_xy_is_homed[(uint32_t)axis])
    {
        return;
    }

    position = &gantry_xy_position_pulses[(uint32_t)axis];

    if (gantry_axis_state[axis].direction ==
        GANTRY_DIRECTION_AWAY_FROM_MOTOR)
    {
        ++(*position);
    }
    else if ((gantry_axis_state[axis].direction ==
              GANTRY_DIRECTION_TOWARD_MOTOR) &&
             (*position > 0U))
    {
        --(*position);
    }
}

void GantryAxis_Init(void)
{
    uint32_t axis;

    BSP_StepperMotor_Init();

    for (axis = 0U; axis < (uint32_t)GANTRY_AXIS_COUNT; ++axis)
    {
        gantry_axis_state[axis].pulse_hz = 0U;
        gantry_axis_state[axis].is_running = false;
    }

    gantry_xy_position_pulses[GANTRY_AXIS_X] = 0U;
    gantry_xy_position_pulses[GANTRY_AXIS_Y] = 0U;
    gantry_xy_is_homed[GANTRY_AXIS_X] = false;
    gantry_xy_is_homed[GANTRY_AXIS_Y] = false;
    gantry_xy_home_active[GANTRY_AXIS_X] = false;
    gantry_xy_home_active[GANTRY_AXIS_Y] = false;
    gantry_xy_home_previous_speed[GANTRY_AXIS_X] = 0U;
    gantry_xy_home_previous_speed[GANTRY_AXIS_Y] = 0U;
    gantry_z_position_pulses = 0U;
    gantry_z_max_descent_pulses = GANTRY_AXIS_DEFAULT_Z_MAX_DESCENT_PULSES;
    gantry_z_referenced = false;

    (void)GantryAxis_SetDirection(GANTRY_AXIS_X,
                                  GANTRY_DIRECTION_TOWARD_MOTOR);
    (void)GantryAxis_SetDirection(GANTRY_AXIS_Y,
                                  GANTRY_DIRECTION_TOWARD_MOTOR);
    (void)GantryAxis_SetDirection(GANTRY_AXIS_Z, GANTRY_DIRECTION_UP);
}

GantryAxisResult_t GantryAxis_SetSpeed(GantryAxis_t axis, uint32_t pulse_hz)
{
    if (!GantryAxis_IsValidAxis(axis))
    {
        return GANTRY_AXIS_ERROR_INVALID_AXIS;
    }

    if ((pulse_hz != 0U) &&
        ((pulse_hz < GANTRY_AXIS_MIN_PULSE_HZ) ||
         (pulse_hz > GANTRY_AXIS_MAX_PULSE_HZ)))
    {
        return GANTRY_AXIS_ERROR_INVALID_SPEED;
    }

    gantry_axis_state[axis].pulse_hz = pulse_hz;
    return GANTRY_AXIS_OK;
}

GantryAxisResult_t GantryAxis_SetXSpeed(uint32_t pulse_hz)
{
    return GantryAxis_SetSpeed(GANTRY_AXIS_X, pulse_hz);
}

GantryAxisResult_t GantryAxis_SetYSpeed(uint32_t pulse_hz)
{
    return GantryAxis_SetSpeed(GANTRY_AXIS_Y, pulse_hz);
}

GantryAxisResult_t GantryAxis_SetZSpeed(uint32_t pulse_hz)
{
    return GantryAxis_SetSpeed(GANTRY_AXIS_Z, pulse_hz);
}

uint32_t GantryAxis_GetSpeed(GantryAxis_t axis)
{
    if (!GantryAxis_IsValidAxis(axis))
    {
        return 0U;
    }

    return gantry_axis_state[axis].pulse_hz;
}

GantryAxisResult_t GantryAxis_SetDirection(GantryAxis_t axis,
                                           GantryDirection_t direction)
{
    if (!GantryAxis_IsValidAxis(axis))
    {
        return GANTRY_AXIS_ERROR_INVALID_AXIS;
    }

    switch (axis)
    {
        case GANTRY_AXIS_X:
            if (direction == GANTRY_DIRECTION_TOWARD_MOTOR)
            {
                BSP_StepperMotor_SetDirection(BSP_STEPPER_MOTOR_1,
                                              GPIO_PIN_SET);
                BSP_StepperMotor_SetDirection(BSP_STEPPER_MOTOR_2,
                                              GPIO_PIN_SET);
            }
            else if (direction == GANTRY_DIRECTION_AWAY_FROM_MOTOR)
            {
                BSP_StepperMotor_SetDirection(BSP_STEPPER_MOTOR_1,
                                              GPIO_PIN_RESET);
                BSP_StepperMotor_SetDirection(BSP_STEPPER_MOTOR_2,
                                              GPIO_PIN_RESET);
            }
            else
            {
                return GANTRY_AXIS_ERROR_INVALID_DIRECTION;
            }
            break;

        case GANTRY_AXIS_Y:
            if (direction == GANTRY_DIRECTION_TOWARD_MOTOR)
            {
                BSP_StepperMotor_SetDirection(BSP_STEPPER_MOTOR_3,
                                              GPIO_PIN_RESET);
            }
            else if (direction == GANTRY_DIRECTION_AWAY_FROM_MOTOR)
            {
                BSP_StepperMotor_SetDirection(BSP_STEPPER_MOTOR_3,
                                              GPIO_PIN_SET);
            }
            else
            {
                return GANTRY_AXIS_ERROR_INVALID_DIRECTION;
            }
            break;

        case GANTRY_AXIS_Z:
            if (direction == GANTRY_DIRECTION_UP)
            {
                BSP_StepperMotor_SetDirection(BSP_STEPPER_MOTOR_4,
                                              GPIO_PIN_RESET);
            }
            else if (direction == GANTRY_DIRECTION_DOWN)
            {
                BSP_StepperMotor_SetDirection(BSP_STEPPER_MOTOR_4,
                                              GPIO_PIN_SET);
            }
            else
            {
                return GANTRY_AXIS_ERROR_INVALID_DIRECTION;
            }
            break;

        default:
            return GANTRY_AXIS_ERROR_INVALID_AXIS;
    }

    gantry_axis_state[axis].direction = direction;
    return GANTRY_AXIS_OK;
}

GantryAxisResult_t GantryAxis_Move(GantryAxis_t axis, uint32_t pulse_count)
{
    uint32_t pulse_index;
    uint32_t half_period_us;
    bool z_lower_limit_clamped = false;
    bool z_depth_limit_clamped = false;
    bool home_switch_reached = false;

    if (!GantryAxis_IsValidAxis(axis))
    {
        return GANTRY_AXIS_ERROR_INVALID_AXIS;
    }

    if (gantry_axis_state[axis].pulse_hz == 0U)
    {
        GantryAxis_WritePulseLow(axis);
        return GANTRY_AXIS_ERROR_SPEED_DISABLED;
    }

    if (pulse_count == 0U)
    {
        GantryAxis_WritePulseLow(axis);
        return GANTRY_AXIS_OK;
    }

    if (axis == GANTRY_AXIS_Z)
    {
        if (!gantry_z_referenced)
        {
            GantryAxis_WritePulseLow(axis);
            return GANTRY_AXIS_ERROR_Z_NOT_REFERENCED;
        }

        if (gantry_axis_state[axis].direction == GANTRY_DIRECTION_DOWN)
        {
            if (gantry_z_position_pulses >= gantry_z_max_descent_pulses)
            {
                GantryAxis_WritePulseLow(axis);
                return GANTRY_AXIS_ERROR_Z_DEPTH_LIMIT;
            }

            if (pulse_count >
                (gantry_z_max_descent_pulses - gantry_z_position_pulses))
            {
                pulse_count = gantry_z_max_descent_pulses -
                              gantry_z_position_pulses;
                z_depth_limit_clamped = true;
            }
        }
        else if (gantry_z_position_pulses == 0U)
        {
            GantryAxis_WritePulseLow(axis);
            return GANTRY_AXIS_ERROR_Z_LOWER_LIMIT;
        }
        else if (pulse_count > gantry_z_position_pulses)
        {
            pulse_count = gantry_z_position_pulses;
            z_lower_limit_clamped = true;
        }
    }

    half_period_us = 500000U / gantry_axis_state[axis].pulse_hz;
    gantry_axis_state[axis].is_running = true;

    for (pulse_index = 0U; pulse_index < pulse_count; ++pulse_index)
    {
        if (!gantry_axis_state[axis].is_running)
        {
            break;
        }

        if (GantryAxis_IsXYAxis(axis) &&
            (gantry_axis_state[axis].direction ==
             GANTRY_DIRECTION_TOWARD_MOTOR) &&
            GantryAxis_IsHomeSwitchTriggered(axis))
        {
            home_switch_reached = true;
            GantryAxis_SetXYHomeReached(axis);
            break;
        }

        GantryAxis_OutputPulse(axis, half_period_us);

        if (axis == GANTRY_AXIS_Z)
        {
            GantryAxis_UpdateZPosition();
        }
        else
        {
            GantryAxis_UpdateXYPosition(axis);
        }
    }

    if (GantryAxis_IsXYAxis(axis) &&
        (gantry_axis_state[axis].direction ==
         GANTRY_DIRECTION_TOWARD_MOTOR) &&
        GantryAxis_IsHomeSwitchTriggered(axis))
    {
        home_switch_reached = true;
        GantryAxis_SetXYHomeReached(axis);
    }

    gantry_axis_state[axis].is_running = false;
    GantryAxis_WritePulseLow(axis);

    if (z_depth_limit_clamped &&
        (gantry_z_position_pulses >= gantry_z_max_descent_pulses))
    {
        return GANTRY_AXIS_ERROR_Z_DEPTH_LIMIT;
    }

    if (z_lower_limit_clamped && (gantry_z_position_pulses == 0U))
    {
        return GANTRY_AXIS_ERROR_Z_LOWER_LIMIT;
    }

    if (home_switch_reached)
    {
        return GANTRY_AXIS_ERROR_HOME_SWITCH_TRIGGERED;
    }

    return GANTRY_AXIS_OK;
}

void GantryAxis_Stop(GantryAxis_t axis)
{
    if (!GantryAxis_IsValidAxis(axis))
    {
        return;
    }

    gantry_axis_state[axis].is_running = false;
    GantryAxis_WritePulseLow(axis);
}

void GantryAxis_StopAll(void)
{
    uint32_t axis;

    for (axis = 0U; axis < (uint32_t)GANTRY_AXIS_COUNT; ++axis)
    {
        gantry_axis_state[axis].is_running = false;
    }

    BSP_StepperMotor_StopAll();
}

bool GantryAxis_IsRunning(GantryAxis_t axis)
{
    if (!GantryAxis_IsValidAxis(axis))
    {
        return false;
    }

    return gantry_axis_state[axis].is_running;
}

bool GantryAxis_IsHomed(GantryAxis_t axis)
{
    if (!GantryAxis_IsXYAxis(axis))
    {
        return false;
    }

    return gantry_xy_is_homed[(uint32_t)axis];
}

uint32_t GantryAxis_GetXPositionPulses(void)
{
    return gantry_xy_position_pulses[GANTRY_AXIS_X];
}

uint32_t GantryAxis_GetYPositionPulses(void)
{
    return gantry_xy_position_pulses[GANTRY_AXIS_Y];
}

uint32_t GantryAxis_GetZPositionPulses(void)
{
    return gantry_z_position_pulses;
}

void GantryAxis_SetZSafeReference(void)
{
    gantry_z_position_pulses = 0U;
    gantry_z_referenced = true;
    GantryAxis_WritePulseLow(GANTRY_AXIS_Z);
}

GantryAxisResult_t GantryAxis_SetZReferencedPosition(
    uint32_t position_pulses)
{
    if (position_pulses > gantry_z_max_descent_pulses)
    {
        return GANTRY_AXIS_ERROR_Z_DEPTH_LIMIT;
    }

    gantry_z_position_pulses = position_pulses;
    gantry_z_referenced = true;
    GantryAxis_WritePulseLow(GANTRY_AXIS_Z);
    return GANTRY_AXIS_OK;
}

GantryAxisResult_t GantryAxis_LiftZToSafeReference(uint32_t pulse_count)
{
    GantryAxisResult_t result;

    if (pulse_count == 0U)
    {
        GantryAxis_SetZSafeReference();
        return GANTRY_AXIS_OK;
    }

    result = GantryAxis_SetDirection(GANTRY_AXIS_Z, GANTRY_DIRECTION_UP);
    if (result != GANTRY_AXIS_OK)
    {
        return result;
    }

    gantry_z_position_pulses = pulse_count;
    gantry_z_referenced = true;

    result = GantryAxis_Move(GANTRY_AXIS_Z, pulse_count);
    if ((result != GANTRY_AXIS_OK) || (gantry_z_position_pulses != 0U))
    {
        gantry_z_position_pulses = 0U;
        gantry_z_referenced = false;
        GantryAxis_WritePulseLow(GANTRY_AXIS_Z);
        return (result != GANTRY_AXIS_OK) ? result :
                                             GANTRY_AXIS_ERROR_Z_NOT_REFERENCED;
    }

    GantryAxis_SetZSafeReference();
    return GANTRY_AXIS_OK;
}

bool GantryAxis_IsZReferenced(void)
{
    return gantry_z_referenced;
}

void GantryAxis_SetZMaxDescentPulses(uint32_t max_descent_pulses)
{
    gantry_z_max_descent_pulses = max_descent_pulses;
    if (gantry_z_position_pulses > gantry_z_max_descent_pulses)
    {
        gantry_z_position_pulses = gantry_z_max_descent_pulses;
    }
}

uint32_t GantryAxis_GetZMaxDescentPulses(void)
{
    return gantry_z_max_descent_pulses;
}

bool GantryAxis_IsZLowerLimitReached(void)
{
    return gantry_z_referenced &&
           (gantry_z_position_pulses >= gantry_z_max_descent_pulses);
}

GantryAxisResult_t GantryAxis_Home(GantryAxis_t axis,
                                   uint32_t max_pulse_count)
{
    GantryAxisResult_t result;
    bool complete = false;

    if (!GantryAxis_IsValidAxis(axis))
    {
        return GANTRY_AXIS_ERROR_INVALID_AXIS;
    }

    if (!GantryAxis_IsXYAxis(axis))
    {
        return GANTRY_AXIS_ERROR_HOME_NOT_SUPPORTED;
    }

    if (max_pulse_count == 0U)
    {
        GantryAxis_WritePulseLow(axis);
        return GANTRY_AXIS_ERROR_HOME_TIMEOUT;
    }

    result = GantryAxis_BeginHome(axis);
    if (result != GANTRY_AXIS_OK)
    {
        return result;
    }

    result = GantryAxis_HomeChunk(axis, max_pulse_count, &complete);
    if (result != GANTRY_AXIS_OK)
    {
        GantryAxis_CancelHome(axis);
        return result;
    }

    if (complete)
    {
        return GANTRY_AXIS_OK;
    }

    GantryAxis_CancelHome(axis);
    return GANTRY_AXIS_ERROR_HOME_TIMEOUT;
}

GantryAxisResult_t GantryAxis_BeginHome(GantryAxis_t axis)
{
    GantryAxisResult_t result;
    uint32_t index;

    if (!GantryAxis_IsXYAxis(axis))
    {
        return GantryAxis_IsValidAxis(axis) ?
                   GANTRY_AXIS_ERROR_HOME_NOT_SUPPORTED :
                   GANTRY_AXIS_ERROR_INVALID_AXIS;
    }

    index = (uint32_t)axis;
    if (!gantry_xy_home_active[index])
    {
        gantry_xy_home_previous_speed[index] = GantryAxis_GetSpeed(axis);
    }

    gantry_xy_is_homed[index] = false;
    gantry_xy_home_active[index] = true;

    result = GantryAxis_SetSpeed(axis, GANTRY_AXIS_HOME_PULSE_HZ);
    if (result != GANTRY_AXIS_OK)
    {
        gantry_xy_home_active[index] = false;
        return result;
    }

    result = GantryAxis_SetDirection(axis, GANTRY_DIRECTION_TOWARD_MOTOR);
    if (result != GANTRY_AXIS_OK)
    {
        (void)GantryAxis_SetSpeed(
            axis, gantry_xy_home_previous_speed[index]);
        gantry_xy_home_active[index] = false;
        return result;
    }

    if (GantryAxis_IsHomeSwitchTriggered(axis))
    {
        GantryAxis_SetXYHomeReached(axis);
        (void)GantryAxis_SetSpeed(
            axis, gantry_xy_home_previous_speed[index]);
        gantry_xy_home_active[index] = false;
    }

    return GANTRY_AXIS_OK;
}

GantryAxisResult_t GantryAxis_HomeChunk(GantryAxis_t axis,
                                        uint32_t pulse_count,
                                        bool *complete)
{
    GantryAxisResult_t result;
    uint32_t index;

    if (complete == NULL)
    {
        return GANTRY_AXIS_ERROR_INVALID_AXIS;
    }
    *complete = false;

    if (!GantryAxis_IsXYAxis(axis))
    {
        return GantryAxis_IsValidAxis(axis) ?
                   GANTRY_AXIS_ERROR_HOME_NOT_SUPPORTED :
                   GANTRY_AXIS_ERROR_INVALID_AXIS;
    }

    index = (uint32_t)axis;
    if (!gantry_xy_home_active[index])
    {
        if (gantry_xy_is_homed[index])
        {
            *complete = true;
            return GANTRY_AXIS_OK;
        }
        return GANTRY_AXIS_ERROR_HOME_TIMEOUT;
    }

    if (pulse_count == 0U)
    {
        return GANTRY_AXIS_OK;
    }

    result = GantryAxis_Move(axis, pulse_count);
    if ((result == GANTRY_AXIS_ERROR_HOME_SWITCH_TRIGGERED) ||
        GantryAxis_IsHomeSwitchTriggered(axis))
    {
        GantryAxis_SetXYHomeReached(axis);
        (void)GantryAxis_SetSpeed(
            axis, gantry_xy_home_previous_speed[index]);
        gantry_xy_home_active[index] = false;
        *complete = true;
        return GANTRY_AXIS_OK;
    }

    return result;
}

void GantryAxis_CancelHome(GantryAxis_t axis)
{
    uint32_t index;

    if (!GantryAxis_IsXYAxis(axis))
    {
        return;
    }

    index = (uint32_t)axis;
    GantryAxis_Stop(axis);
    if (gantry_xy_home_active[index])
    {
        (void)GantryAxis_SetSpeed(
            axis, gantry_xy_home_previous_speed[index]);
    }
    gantry_xy_home_active[index] = false;
}

GantryAxisResult_t GantryAxis_HomeX(uint32_t max_pulse_count)
{
    return GantryAxis_Home(GANTRY_AXIS_X, max_pulse_count);
}

GantryAxisResult_t GantryAxis_HomeY(uint32_t max_pulse_count)
{
    return GantryAxis_Home(GANTRY_AXIS_Y, max_pulse_count);
}

GantryAxisResult_t GantryAxis_MoveXTowardMotor(uint32_t pulse_count)
{
    GantryAxisResult_t result =
        GantryAxis_SetDirection(GANTRY_AXIS_X,
                                GANTRY_DIRECTION_TOWARD_MOTOR);

    if (result != GANTRY_AXIS_OK)
    {
        return result;
    }

    return GantryAxis_Move(GANTRY_AXIS_X, pulse_count);
}

GantryAxisResult_t GantryAxis_MoveXAwayFromMotor(uint32_t pulse_count)
{
    GantryAxisResult_t result =
        GantryAxis_SetDirection(GANTRY_AXIS_X,
                                GANTRY_DIRECTION_AWAY_FROM_MOTOR);

    if (result != GANTRY_AXIS_OK)
    {
        return result;
    }

    return GantryAxis_Move(GANTRY_AXIS_X, pulse_count);
}

GantryAxisResult_t GantryAxis_MoveYTowardMotor(uint32_t pulse_count)
{
    GantryAxisResult_t result =
        GantryAxis_SetDirection(GANTRY_AXIS_Y,
                                GANTRY_DIRECTION_TOWARD_MOTOR);

    if (result != GANTRY_AXIS_OK)
    {
        return result;
    }

    return GantryAxis_Move(GANTRY_AXIS_Y, pulse_count);
}

GantryAxisResult_t GantryAxis_MoveYAwayFromMotor(uint32_t pulse_count)
{
    GantryAxisResult_t result =
        GantryAxis_SetDirection(GANTRY_AXIS_Y,
                                GANTRY_DIRECTION_AWAY_FROM_MOTOR);

    if (result != GANTRY_AXIS_OK)
    {
        return result;
    }

    return GantryAxis_Move(GANTRY_AXIS_Y, pulse_count);
}

GantryAxisResult_t GantryAxis_MoveZUp(uint32_t pulse_count)
{
    GantryAxisResult_t result =
        GantryAxis_SetDirection(GANTRY_AXIS_Z, GANTRY_DIRECTION_UP);

    if (result != GANTRY_AXIS_OK)
    {
        return result;
    }

    return GantryAxis_Move(GANTRY_AXIS_Z, pulse_count);
}

GantryAxisResult_t GantryAxis_MoveZDown(uint32_t pulse_count)
{
    GantryAxisResult_t result =
        GantryAxis_SetDirection(GANTRY_AXIS_Z, GANTRY_DIRECTION_DOWN);

    if (result != GANTRY_AXIS_OK)
    {
        return result;
    }

    return GantryAxis_Move(GANTRY_AXIS_Z, pulse_count);
}

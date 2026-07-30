#include "pid_controller.h"

#include <float.h>

static bool PID_IsFinite(float value)
{
    return ((value >= -FLT_MAX) && (value <= FLT_MAX));
}

static float PID_Clamp(float value, float minimum, float maximum)
{
    if (value > maximum)
    {
        return maximum;
    }

    if (value < minimum)
    {
        return minimum;
    }

    return value;
}

static bool PID_IsConfigValid(const PID_Config_t *config)
{
    if (config == 0)
    {
        return false;
    }

    if (!PID_IsFinite(config->kp) ||
        !PID_IsFinite(config->ki) ||
        !PID_IsFinite(config->kd) ||
        !PID_IsFinite(config->output_min) ||
        !PID_IsFinite(config->output_max) ||
        !PID_IsFinite(config->integral_min) ||
        !PID_IsFinite(config->integral_max) ||
        !PID_IsFinite(config->deadband) ||
        !PID_IsFinite(config->max_sample_time_s))
    {
        return false;
    }

    if ((config->kp < 0.0f) ||
        (config->ki < 0.0f) ||
        (config->kd < 0.0f) ||
        (config->deadband < 0.0f) ||
        (config->max_sample_time_s <= 0.0f))
    {
        return false;
    }

    if ((config->output_min >= config->output_max) ||
        (config->output_min > 0.0f) ||
        (config->output_max < 0.0f))
    {
        return false;
    }

    if ((config->integral_min > config->integral_max) ||
        (config->integral_min > 0.0f) ||
        (config->integral_max < 0.0f))
    {
        return false;
    }

    return true;
}

bool PID_Init(PID_t *pid, const PID_Config_t *config)
{
    if (pid == 0)
    {
        return false;
    }

    pid->initialized = false;
    pid->integral = 0.0f;
    pid->previous_error = 0.0f;
    pid->output = 0.0f;
    pid->has_previous_error = false;

    if (!PID_IsConfigValid(config))
    {
        return false;
    }

    pid->config = *config;
    pid->initialized = true;
    return true;
}

void PID_Reset(PID_t *pid)
{
    if (pid == 0)
    {
        return;
    }

    pid->integral = 0.0f;
    pid->previous_error = 0.0f;
    pid->output = 0.0f;
    pid->has_previous_error = false;
}

bool PID_Update(PID_t *pid,
                float target,
                float measurement,
                float sample_time_s,
                float *output)
{
    float error;
    float absolute_error;
    float new_integral;
    float derivative = 0.0f;
    float new_output;

    if (output == 0)
    {
        return false;
    }

    *output = 0.0f;

    if ((pid == 0) || !pid->initialized ||
        !PID_IsFinite(target) ||
        !PID_IsFinite(measurement) ||
        !PID_IsFinite(sample_time_s) ||
        (sample_time_s <= 0.0f) ||
        (sample_time_s > pid->config.max_sample_time_s))
    {
        return false;
    }

    error = target - measurement;
    if (!PID_IsFinite(error))
    {
        return false;
    }

    absolute_error = (error < 0.0f) ? -error : error;
    if (absolute_error <= pid->config.deadband)
    {
        pid->integral = 0.0f;
        pid->previous_error = 0.0f;
        pid->output = 0.0f;
        pid->has_previous_error = false;
        return true;
    }

    new_integral = pid->integral + (error * sample_time_s);
    new_integral = PID_Clamp(new_integral,
                             pid->config.integral_min,
                             pid->config.integral_max);

    if (pid->has_previous_error)
    {
        derivative = (error - pid->previous_error) / sample_time_s;
    }

    new_output = (pid->config.kp * error) +
                 (pid->config.ki * new_integral) +
                 (pid->config.kd * derivative);

    if (!PID_IsFinite(new_output))
    {
        return false;
    }

    new_output = PID_Clamp(new_output,
                           pid->config.output_min,
                           pid->config.output_max);

    pid->integral = new_integral;
    pid->previous_error = error;
    pid->output = new_output;
    pid->has_previous_error = true;
    *output = new_output;

    return true;
}

#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

#include <stdbool.h>

typedef struct
{
    float kp;
    float ki;
    float kd;
    float output_min;
    float output_max;
    float integral_min;
    float integral_max;
    float deadband;
    float max_sample_time_s;
} PID_Config_t;

typedef struct
{
    PID_Config_t config;
    float integral;
    float previous_error;
    float output;
    bool has_previous_error;
    bool initialized;
} PID_t;

bool PID_Init(PID_t *pid, const PID_Config_t *config);
void PID_Reset(PID_t *pid);
bool PID_Update(PID_t *pid,
                float target,
                float measurement,
                float sample_time_s,
                float *output);

#endif /* PID_CONTROLLER_H */

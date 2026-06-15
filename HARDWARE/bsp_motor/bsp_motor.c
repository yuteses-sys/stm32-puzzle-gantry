#include "bsp_motor.h"

#define MOTOR_MAX_SPEED      8399
#define MOTOR_MIN_SPEED     -8399
#define MOTOR_STOP            0 

extern TIM_HandleTypeDef htim9;
extern TIM_HandleTypeDef htim10;
extern TIM_HandleTypeDef htim11;


//总的结构体 再分单份的左右部分
typedef struct {
    TIM_HandleTypeDef  *htim_1;
    int32_t channel_1;

    TIM_HandleTypeDef  *htim_2;
    int32_t channel_2;

    int32_t Output_Max;
    int32_t Output_Min;
}Motor_Choose_t;
//左右电机分别
static Motor_Choose_t Motor_L = 
{    
    &htim11, TIM_CHANNEL_1,//大 正
    &htim10, TIM_CHANNEL_1,

    MOTOR_MAX_SPEED,
    MOTOR_MIN_SPEED
};

static Motor_Choose_t Motor_R = 
{    
    &htim9, TIM_CHANNEL_2,//大 正
    &htim9, TIM_CHANNEL_1,

    MOTOR_MAX_SPEED,
    MOTOR_MIN_SPEED
};

static void bsp_motor_pwm_init(Motor_Choose_t *Motor_x)
{
    HAL_TIM_PWM_Start(Motor_x->htim_1, Motor_x->channel_1);
    HAL_TIM_PWM_Start(Motor_x->htim_2, Motor_x->channel_2);

    __HAL_TIM_SET_COMPARE(Motor_x->htim_1, Motor_x->channel_1, 0);
    __HAL_TIM_SET_COMPARE(Motor_x->htim_2, Motor_x->channel_2, 0);
}

void BSP_Motor_Init(void)
{
    bsp_motor_pwm_init(&Motor_L);
    bsp_motor_pwm_init(&Motor_R);
}

//限幅函数
static void bsp_motor_limit_speed(int16_t *speed)
{
    if (speed == NULL)return;

    *speed = (*speed > MOTOR_MAX_SPEED) ? MOTOR_MAX_SPEED : *speed;   
    *speed = (*speed < MOTOR_MIN_SPEED) ? MOTOR_MIN_SPEED : *speed; 
}

static void bsp_motor_set_speed(Motor_Choose_t *Motor_x, int16_t speed)
{
    int16_t pwm_1 = 0;
    int16_t pwm_2 = 0;

    bsp_motor_limit_speed(&speed);

    if(speed > 0)
    {
        pwm_1 = MOTOR_MAX_SPEED;
        pwm_2 = MOTOR_MAX_SPEED - speed;
    }
    else if(speed < 0)
    {
        pwm_1 = MOTOR_MAX_SPEED + speed;
        pwm_2 = MOTOR_MAX_SPEED;
    }
    else if(speed == 0)
    {
        pwm_1 = MOTOR_MAX_SPEED;
        pwm_2 = MOTOR_MAX_SPEED;
    }

    __HAL_TIM_SET_COMPARE(Motor_x->htim_1, Motor_x->channel_1, pwm_1);
    __HAL_TIM_SET_COMPARE(Motor_x->htim_2, Motor_x->channel_2, pwm_2);

}
void BSP_Motor_SetLeftSpeed(int16_t speed)
{
    bsp_motor_set_speed(&Motor_L, speed);
}
void BSP_Motor_SetRightSpeed(int16_t speed)
{
    bsp_motor_set_speed(&Motor_R, speed);
}

void BSP_Motor_Stop(void)
{
    bsp_motor_set_speed(&Motor_R, MOTOR_STOP);
    bsp_motor_set_speed(&Motor_L, MOTOR_STOP);
}

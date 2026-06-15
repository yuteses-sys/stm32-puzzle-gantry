#include "car_app.h"

#include "bsp_encoder.h"
#include "bsp_imu.h"
#include "bsp_motor.h"
#include "bsp_oled.h"
#include "bsp_servo.h"
#include "pid_controller.h"
#include "uart1.h"

#define ENCODER_SAMPLE_MS               20U
#define COMMAND_TIMEOUT_MS              500U
#define ENCODER_LINES_PER_MOTOR_REV     500LL
#define ENCODER_QUADRATURE_MULTIPLIER   4LL
#define MOTOR_GEAR_RATIO                30LL
#define ENCODER_COUNTS_PER_WHEEL_REV    (ENCODER_LINES_PER_MOTOR_REV * \
                                         ENCODER_QUADRATURE_MULTIPLIER * \
                                         MOTOR_GEAR_RATIO)
#define WHEEL_DIAMETER_MM               65LL
#define PI_X10000                       31416LL
#define WHEEL_CIRCUMFERENCE_UM          ((WHEEL_DIAMETER_MM * PI_X10000) / 10LL)
#define STEERING_CDEG_PER_DEGREE        100
#define PID_TARGET_MAX                  32767LL
#define PID_TARGET_MIN                  (-32767LL - 1LL)

static void CarApp_ShowTestState(const char *state_text);
static void CarApp_ShowSigned(uint8_t x, uint8_t y, int32_t value, uint8_t len);
static void CarApp_SetCommand(const ROS_Command_t *command);
static void CarApp_StopControl(void);
static int16_t SpeedMmpsToEncoderCount(int32_t speed_mm_s);

static int32_t target_speed_mm_s = 0;
static int16_t target_steering_cdeg = 0;
static uint32_t command_update_tick = 0U;
static uint8_t command_valid = 0U;
static uint8_t imu_ready = 0U;
static ROS_Command_t ros_command = {0};

void CarApp_Init(void)
{
    uint8_t imu_id = 0U;

    BSP_Encoder_Init();
    BSP_Motor_Init();
    BSP_Motor_Stop();

    if ((bsp_imu_Init() == 0U) &&
        (bsp_imu_CheckDevice(&imu_id) == 0U) &&
        (imu_id == ICM20948_WHO_AM_I_VALUE))
    {
        imu_ready = 1U;
    }

    BSP_OLED_Init();
    BSP_OLED_ShowString(0, 0, "ROS CAR", 2);
    BSP_OLED_ShowString(0, 20, "OLED OK", 1);
    BSP_OLED_ShowString(0,
                        32,
                        (imu_ready != 0U) ? "IMU OK" : "IMU ERROR",
                        1);
    BSP_OLED_Refresh();

    bsp_servo_Init();
    bsp_servo_SetAngle(0);
    PID_Reset(&Motor_Left_PID);
    PID_Reset(&Motor_Right_PID);
}

static void CarApp_SetCommand(const ROS_Command_t *command)
{
    if ((command == NULL) || (command->valid == 0U))
    {
        return;
    }

    target_speed_mm_s = command->speed_mm_s;
    target_steering_cdeg = command->steering_cdeg;
    command_update_tick = command->update_tick;
    command_valid = 1U;
}

void CarApp_Update(void)
{
    static uint32_t last_encoder_tick = 0U;
    static int16_t left_pwm = 0;
    static int16_t right_pwm = 0;
    uint32_t now;

    if (BSP_UART1_Process(&ros_command) != 0U)
    {
        CarApp_SetCommand(&ros_command);
    }

    now = HAL_GetTick();

    if ((command_valid != 0U) &&
        ((now - command_update_tick) > COMMAND_TIMEOUT_MS))
    {
        CarApp_StopControl();
    }

    if (command_valid != 0U)
    {
        bsp_servo_SetAngle((int16_t)(target_steering_cdeg /
                                    STEERING_CDEG_PER_DEGREE));
    }
    else
    {
        bsp_servo_SetAngle(0);
    }

    if ((now - last_encoder_tick) >= ENCODER_SAMPLE_MS)
    {
        int32_t left_delta;
        int32_t right_delta;
        int16_t target_count;
        int16_t gyro_x = 0;
        int16_t gyro_y = 0;
        int16_t gyro_z = 0;

        last_encoder_tick = now;

        BSP_Encoder_Update();

        left_delta = BSP_Encoder_GetLeftDelta();
        right_delta = BSP_Encoder_GetRightDelta();

        if (imu_ready != 0U)
        {
            (void)bsp_imu_ReadGyro(&gyro_x, &gyro_y, &gyro_z);
        }

        target_count = SpeedMmpsToEncoderCount(target_speed_mm_s);

        if ((command_valid == 0U) || (target_count == 0))
        {
            PID_Reset(&Motor_Left_PID);
            PID_Reset(&Motor_Right_PID);
            BSP_Motor_Stop();
        }
        else
        {
            left_pwm = PID_Position_Calculate(&Motor_Left_PID,
                                              target_count,
                                              (int16_t)left_delta);

            right_pwm = PID_Position_Calculate(&Motor_Right_PID,
                                               target_count,
                                               (int16_t)right_delta);

            BSP_Motor_SetLeftSpeed(left_pwm);
            BSP_Motor_SetRightSpeed(right_pwm);
        }

        (void)BSP_UART1_SendTelemetry(left_delta,
                                      right_delta,
                                      gyro_z,
                                      now);
    }

}

static void CarApp_StopControl(void)
{
    target_speed_mm_s = 0;
    target_steering_cdeg = 0;
    command_valid = 0U;

    PID_Reset(&Motor_Left_PID);
    PID_Reset(&Motor_Right_PID);
    BSP_Motor_Stop();
    bsp_servo_SetAngle(0);
}

static int16_t SpeedMmpsToEncoderCount(int32_t speed_mm_s)
{
    int64_t target_count;

    target_count = (int64_t)speed_mm_s *
                   ENCODER_SAMPLE_MS *
                   ENCODER_COUNTS_PER_WHEEL_REV;
    target_count /= WHEEL_CIRCUMFERENCE_UM;

    if (target_count > PID_TARGET_MAX)
    {
        target_count = PID_TARGET_MAX;
    }
    else if (target_count < PID_TARGET_MIN)
    {
        target_count = PID_TARGET_MIN;
    }

    return (int16_t)target_count;
}

static void CarApp_ShowTestState(const char *state_text)
{
    int32_t left_delta = BSP_Encoder_GetLeftDelta();
    int32_t right_delta = BSP_Encoder_GetRightDelta();
    int32_t left_total = BSP_Encoder_GetLeftTotalCount();
    int32_t right_total = BSP_Encoder_GetRightTotalCount();

    BSP_OLED_ClearBuffer();
    BSP_OLED_ShowString(0, 0, state_text, 1);
    BSP_OLED_ShowString(0, 12, "LD:", 1);
    CarApp_ShowSigned(24, 12, left_delta, 6U);
    BSP_OLED_ShowString(0, 24, "RD:", 1);
    CarApp_ShowSigned(24, 24, right_delta, 6U);
    BSP_OLED_ShowString(0, 36, "LT:", 1);
    CarApp_ShowSigned(24, 36, left_total, 7U);
    BSP_OLED_ShowString(0, 48, "RT:", 1);
    CarApp_ShowSigned(24, 48, right_total, 7U);
    BSP_OLED_Refresh();
}

static void CarApp_ShowSigned(uint8_t x, uint8_t y, int32_t value, uint8_t len)
{
    uint32_t abs_value;

    if (value < 0)
    {
        BSP_OLED_ShowChar(x, y, '-', 1);
        abs_value = (uint32_t)(-(value + 1)) + 1U;
    }
    else
    {
        BSP_OLED_ShowChar(x, y, '+', 1);
        abs_value = (uint32_t)value;
    }

    BSP_OLED_ShowNumber((uint8_t)(x + 8U), y, abs_value, len, 1);
}

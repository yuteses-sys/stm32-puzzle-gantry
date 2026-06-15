#include "bsp_encoder.h"

#define ENCODER_LEFT_DIR       1
#define ENCODER_RIGHT_DIR      -1

typedef struct {
    TIM_HandleTypeDef *htim;
    int8_t dir;
    int32_t delta_count;
    int32_t total_count;
} Encoder_t;

static Encoder_t Encoder_L = {
    &htim2,
    ENCODER_LEFT_DIR,
    0,
    0
};

static Encoder_t Encoder_R = {
    &htim3,
    ENCODER_RIGHT_DIR,
    0,
    0
};

static void bsp_encoder_update_one(Encoder_t *encoder);
static int16_t bsp_encoder_read_delta(Encoder_t *encoder);

void BSP_Encoder_Reset(void)
{
    __HAL_TIM_SET_COUNTER(Encoder_L.htim, 0);
    __HAL_TIM_SET_COUNTER(Encoder_R.htim, 0);

    Encoder_L.delta_count = 0;
    Encoder_R.delta_count = 0;
    Encoder_L.total_count = 0;
    Encoder_R.total_count = 0;
}

void BSP_Encoder_Init(void)
{
    if (HAL_TIM_Encoder_Start(Encoder_L.htim, TIM_CHANNEL_ALL) != HAL_OK)
    {
        Error_Handler();
    }

    if (HAL_TIM_Encoder_Start(Encoder_R.htim, TIM_CHANNEL_ALL) != HAL_OK)
    {
        Error_Handler();
    }

    BSP_Encoder_Reset();
}

void BSP_Encoder_Update(void)
{
    bsp_encoder_update_one(&Encoder_L);
    bsp_encoder_update_one(&Encoder_R);
}

int32_t BSP_Encoder_GetLeftCount(void)
{
    return BSP_Encoder_GetLeftTotalCount();
}

int32_t BSP_Encoder_GetRightCount(void)
{
    return BSP_Encoder_GetRightTotalCount();
}

int32_t BSP_Encoder_GetLeftDelta(void)
{
    return Encoder_L.delta_count;
}

int32_t BSP_Encoder_GetRightDelta(void)
{
    return Encoder_R.delta_count;
}

int32_t BSP_Encoder_GetLeftTotalCount(void)
{
    return Encoder_L.total_count;
}

int32_t BSP_Encoder_GetRightTotalCount(void)
{
    return Encoder_R.total_count;
}

static void bsp_encoder_update_one(Encoder_t *encoder)
{
    int32_t delta = (int32_t)bsp_encoder_read_delta(encoder);

    __HAL_TIM_SET_COUNTER(encoder->htim, 0);

    encoder->delta_count = delta * encoder->dir;
    encoder->total_count += encoder->delta_count;
}

static int16_t bsp_encoder_read_delta(Encoder_t *encoder)
{
    return (int16_t)((uint16_t)__HAL_TIM_GET_COUNTER(encoder->htim));
}

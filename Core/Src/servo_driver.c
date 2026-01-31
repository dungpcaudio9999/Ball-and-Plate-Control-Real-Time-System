#include "servo_driver.h"
#include "global.h" // Chứa extern htim2

void Servo_Init_Start(void) {
    // [ORIGINAL CONFIG] Servo X = PA0 (TIM2_CH1), Servo Y = PA1 (TIM2_CH2)
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
}

void Servo_Set_Angle(uint8_t channel, float angle) {
    if (angle < 0) angle = 0;
    if (angle > 180) angle = 180;

    uint32_t pulse = (uint32_t)(500 + (angle * 2000.0f / 180.0f));

    if (channel == 1) g_sysState.servo_x_pulse = pulse;
    else g_sysState.servo_y_pulse = pulse;

    if (channel == 1) {
        // Servo X -> TIM2 Channel 1
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, pulse);
    }
    else {
        // Servo Y -> TIM2 Channel 2
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, pulse);
    }
}
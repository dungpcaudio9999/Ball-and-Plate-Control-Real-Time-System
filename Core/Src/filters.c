/*
 * filters.c
 *
 *  Created on: Jan 10, 2026
 *      Author: dungchi
 */

#include "filters.h"

// Alpha càng gần 1 thì càng tin tưởng Gyro (mượt nhưng trôi), gần 0 thì tin Accel (ồn nhưng không trôi)
#define FILTER_ALPHA 0.99f

void Filter_Complementary(float accel_angle, float gyro_rate, float dt, float *out_angle) {
    // Công thức: Angle = alpha * (Angle_prev + Gyro * dt) + (1 - alpha) * Accel
    *out_angle = FILTER_ALPHA * (*out_angle + gyro_rate * dt) + (1.0f - FILTER_ALPHA) * accel_angle;
}

// Alpha (0.0 - 1.0):
// - Gần 1: Rất mượt nhưng đáp ứng chậm (dùng cho servo)
// - Gần 0: Ít lọc, đáp ứng nhanh (dùng cho cảm biến ít nhiễu)
void Filter_EMA(float current, float *filtered, float alpha) {
    *filtered = alpha * (*filtered) + (1.0f - alpha) * current;
}

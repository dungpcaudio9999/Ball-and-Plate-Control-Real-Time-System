/*
 * safety.c
 *
 *  Created on: Jan 10, 2026
 *      Author: dungchi
 */

#include "safety.h"
#include "servo_driver.h"

void Safety_Check(void) {
    // Nếu góc nghiêng quá lớn (bóng rơi hoặc cảm biến lỗi)
    if (g_sysState.pitch_meas > MAX_SAFETY_ANGLE || g_sysState.pitch_meas < -MAX_SAFETY_ANGLE ||
        g_sysState.roll_meas > MAX_SAFETY_ANGLE || g_sysState.roll_meas < -MAX_SAFETY_ANGLE) {

        g_sysState.safety_cutout = true;
        g_sysState.system_ready = false;

        // Đưa servo về phẳng để tránh hỏng cơ khí
        // [FIX CONFLICT] Do not force set angle here, let App_Control handle it or just set flag.
        // Servo_Set_Angle(1, 90);
        // Servo_Set_Angle(2, 90);
    } else {
        g_sysState.safety_cutout = false;
    }
}

/*
 * storage.c
 *
 *  Created on: Jan 10, 2026
 *      Author: dungchi
 */

#include "storage.h"

void Storage_Load_PID(PID_Config_t *pPos_X, PID_Config_t *pPos_Y,
                      PID_Config_t *pAng_X, PID_Config_t *pAng_Y) {

    // --- 1. TRỤC X ---

    // OUTER LOOP: Vị trí (Camera) -> Output: Góc nghiêng mong muốn (Degree)
    pPos_X->Kp = 0.35f;   // Tăng nhẹ nếu bóng về tâm chậm
    pPos_X->Ki = 0.01f;   // Rất nhỏ để khử sai số tĩnh
    pPos_X->Kd = 0.25f;   // Giảm dao động khi bóng lướt qua tâm
    pPos_X->outMin = -12.0f; // Chỉ cho phép bàn nghiêng tối đa 12 độ
    pPos_X->outMax = 12.0f;

    // INNER LOOP: Góc nghiêng (IMU) -> Output: Góc Servo bù thêm
    // INNER LOOP: Góc nghiêng (IMU) -> Output: Góc Servo bù thêm
    pAng_X->Kp = 0.4f;    // Giam cuc manh Kp (Very Soft)
    pAng_X->Ki = 0.0f;    
    pAng_X->Kd = 0.0f;    // Tat han D de khong bi nhieu
    pAng_X->outMin = -20.0f; // Giới hạn bù servo
    pAng_X->outMax = 20.0f;

    // --- 2. TRỤC Y (Copy từ X nếu bàn vuông) ---
    *pPos_Y = *pPos_X;
    *pAng_Y = *pAng_X;
}

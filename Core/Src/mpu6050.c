/*
 * mpu6050.c
 *
 *  Created on: Jan 10, 2026
 *      Author: dungchi
 */

#include "mpu6050.h"
#include "filters.h"
#include <math.h>

#define MPU_ADDR 0xD0
#define RAD_TO_DEG 57.295779513082320876798154814105f

float gyro_x_offset = 0;
float gyro_y_offset = 0;
float gyro_z_offset = 0;

void MPU6050_Calibrate_Gyro(void) {
    float x_sum = 0, y_sum = 0, z_sum = 0;
    uint8_t buffer[6];
    int16_t gx, gy, gz;
    
    // Đọc 500 mẫu để lấy trung bình
    for (int i = 0; i < 500; i++) {
        HAL_I2C_Mem_Read(&hi2c1, MPU_ADDR, 0x43, 1, buffer, 6, 100);
        gx = (int16_t)(buffer[0] << 8 | buffer[1]);
        gy = (int16_t)(buffer[2] << 8 | buffer[3]);
        gz = (int16_t)(buffer[4] << 8 | buffer[5]);
        
        x_sum += gx;
        y_sum += gy;
        z_sum += gz;
        HAL_Delay(2); // Delay nhỏ giữa các lần đọc
    }
    
    gyro_x_offset = x_sum / 500.0f;
    gyro_y_offset = y_sum / 500.0f;
    gyro_z_offset = z_sum / 500.0f;
}

void MPU6050_Init_Hw(void) {
    uint8_t check;
    uint8_t data;

    // 1. Check ID
    HAL_I2C_Mem_Read(&hi2c1, MPU_ADDR, 0x75, 1, &check, 1, 100);
    if (check == 0x68) {
        // 2. Wake up (Power Management 1)
        data = 0;
        HAL_I2C_Mem_Write(&hi2c1, MPU_ADDR, 0x6B, 1, &data, 1, 100);
        g_sysState.system_ready = true;
    }
}

void MPU6050_Read_Process(void) {
    uint8_t buffer[14];
    int16_t ax, ay, az, gx, gy, gz;

    // Đọc 14 thanh ghi (Accel, Temp, Gyro) bắt đầu từ 0x3B
    // THEM CHECK LOI I2C
    if (HAL_I2C_Mem_Read(&hi2c1, MPU_ADDR, 0x3B, 1, buffer, 14, 10) != HAL_OK) {
        // I2C Loi -> Khong cap nhat bien, giu gia tri cu de tranh servo giat VE 0
        g_sysState.system_ready = false; // Bao loi
        return; 
    }
    
    // Neu doc thanh cong -> Clear loi
    g_sysState.system_ready = true;

    ax = (int16_t)(buffer[0] << 8 | buffer[1]);
    ay = (int16_t)(buffer[2] << 8 | buffer[3]);
    az = (int16_t)(buffer[4] << 8 | buffer[5]);
    gx = (int16_t)(buffer[8] << 8 | buffer[9]);
    gy = (int16_t)(buffer[10] << 8 | buffer[11]);
    gz = (int16_t)(buffer[12] << 8 | buffer[13]);

    (void)gz;

    // Tính toán Accel Angle
    float acc_roll  = atan2(ay, az) * RAD_TO_DEG;
    float acc_pitch = atan2(-ax, sqrt(ay*ay + az*az)) * RAD_TO_DEG;

    // Gyro rate (LSB Sensitivity 131 cho +/- 250dps)
    float gyro_x_rate = (gx - gyro_x_offset) / 131.0f;
    float gyro_y_rate = (gy - gyro_y_offset) / 131.0f;

    // Áp dụng bộ lọc bù
    Filter_Complementary(acc_pitch, gyro_y_rate, DT_SEC, &g_sysState.pitch_meas);
    Filter_Complementary(acc_roll,  gyro_x_rate, DT_SEC, &g_sysState.roll_meas);
    
    // [FIX NAN] Kiểm tra lỡ có giá trị NaN thì reset về 0 ngay
    if (isnan(g_sysState.pitch_meas)) g_sysState.pitch_meas = 0.0f;
    if (isnan(g_sysState.roll_meas)) g_sysState.roll_meas = 0.0f;
}

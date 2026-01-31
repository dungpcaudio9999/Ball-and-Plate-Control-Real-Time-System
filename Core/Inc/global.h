/* Core/Inc/global.h */
#ifndef INC_GLOBAL_H_
#define INC_GLOBAL_H_

#include <stdint.h>
#include <stdbool.h>
#include "main.h" 
#include "pid.h" // <--- THÊM DÒNG NÀY để lấy struct PID

// --- CONFIGURATION ---
#define DT_SEC              0.01f
#define CENTER_X            160.0f
#define CENTER_Y            120.0f
#define MAX_TILT_ANGLE      15.0f
#define MAX_SAFETY_ANGLE    60.0f

// --- DATA STRUCTURES ---

// [QUAN TRỌNG]: ĐÃ XÓA typedef struct PID_Config_t ở đây (vì đã có bên pid.h)

typedef struct {
    // Input
    float ball_x_meas, ball_y_meas;
    float pitch_meas, roll_meas;
    // Output
    float pitch_target, roll_target;
    float servo_x_angle, servo_y_angle;
    uint32_t servo_x_pulse, servo_y_pulse; // Thêm biến lưu độ rộng xung (us)
    // Flags
    bool is_ball_detected;
    bool system_ready;
    bool safety_cutout;
} SystemState_t;

extern SystemState_t g_sysState;
extern I2C_HandleTypeDef hi2c1;
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3; // Added TIM3
extern UART_HandleTypeDef huart1;

// Extern các biến PID (OK vì đã include pid.h)
extern PID_Config_t pidPosX, pidPosY;
extern PID_Config_t pidAngleX, pidAngleY;

#endif /* INC_GLOBAL_H_ */
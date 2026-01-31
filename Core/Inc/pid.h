/* Core/Inc/pid.h */
#ifndef INC_PID_H_
#define INC_PID_H_

#include <stdint.h>

// --- ĐỊNH NGHĨA STRUCT GỐC TẠI ĐÂY ---
typedef struct {
    float Kp, Ki, Kd;
    float integral, prevError;
    float outMin, outMax;
    // [REF ALIGN] New fields for Reference Logic
    uint8_t isInverted;      // 0: Normal, 1: Inverted
    float maxChangePerSec;   // Slew Rate Limit (Output units per second)
    float prevOutput;        // Tracking for Slew Rate
} PID_Config_t;

// Prototype hàm PID
void PID_Init(PID_Config_t *pid, float kp, float ki, float kd, float min, float max);
void PID_Reset(PID_Config_t *pid);
float PID_Compute(PID_Config_t *pid, float setpoint, float measured);

#endif /* INC_PID_H_ */
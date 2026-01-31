/* Core/Src/pid.c */
#include "pid.h"
#include "global.h" // <--- THÊM DÒNG NÀY ĐỂ LẤY DT_SEC

void PID_Init(PID_Config_t *pid, float kp, float ki, float kd, float min, float max) {
    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;
    pid->outMin = min;
    pid->outMax = max;
    
    // Defaults
    pid->isInverted = 0;
    pid->maxChangePerSec = 0.0f; // 0 means ignored/unlimited
    
    PID_Reset(pid);
}

void PID_Reset(PID_Config_t *pid) {
    pid->integral = 0.0f;
    pid->prevError = 0.0f;
    pid->prevOutput = 0.0f;
}


float PID_Compute(PID_Config_t *pid, float setpoint, float measured) {
    float error;

    // [REF ALIGN 1] Inversion Logic
    if (pid->isInverted) {
        error = measured - setpoint;
    } else {
        error = setpoint - measured;
    }

    // [REF ALIGN 2] Distinct Integral Clamping (Anti-windup)
    // Reference uses hardcoded +/- 150. We use a defined ratio or separate limit if needed.
    // For now, clamp to Output Max/Min effectively.
    pid->integral += error * DT_SEC;
    if (pid->integral > pid->outMax) pid->integral = pid->outMax;
    else if (pid->integral < pid->outMin) pid->integral = pid->outMin;

    // Calculate Terms
    float P = pid->Kp * error;
    float I = pid->Ki * pid->integral;
    float D = pid->Kd * (error - pid->prevError) / DT_SEC;
    
    pid->prevError = error;

    float output = P + I + D;

    // [REF ALIGN 3] Slew Rate Limiting (Combats Jitter & Violent Moves)
    if (pid->maxChangePerSec > 0.0f) {
        float maxChange = pid->maxChangePerSec * DT_SEC;
        float change = output - pid->prevOutput;
        
        if (change > maxChange) change = maxChange;
        else if (change < -maxChange) change = -maxChange;
        
        output = pid->prevOutput + change;
    }

    // [REF ALIGN 4] Final Output Clamping
    if (output > pid->outMax) output = pid->outMax;
    else if (output < pid->outMin) output = pid->outMin;

    pid->prevOutput = output;
    return output;
}
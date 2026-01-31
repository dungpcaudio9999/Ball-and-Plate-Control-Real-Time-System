/* Core/Inc/app_control.h */
#ifndef INC_APP_CONTROL_H_
#define INC_APP_CONTROL_H_

#include "global.h" // Để lấy các define khác nếu cần
#include "pid.h"    // <--- BẮT BUỘC CÓ để hiểu PID_Config_t là gì

void App_Control_Init(void);
void App_Control_Loop(void);

extern PID_Config_t pidPosX, pidPosY;      
extern PID_Config_t pidAngleX, pidAngleY;

void App_Control_UpdatePID(float kp, float ki, float kd);

#endif /* INC_APP_CONTROL_H_ */
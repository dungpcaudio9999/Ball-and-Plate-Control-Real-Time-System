/*
 * mpu6050.h
 *
 *  Created on: Jan 10, 2026
 *      Author: dungchi
 */

#ifndef INC_MPU6050_H_
#define INC_MPU6050_H_

#include "global.h"
void MPU6050_Init_Hw(void);
void MPU6050_Calibrate_Gyro(void);
void MPU6050_Read_Process(void);

#endif /* INC_MPU6050_H_ */

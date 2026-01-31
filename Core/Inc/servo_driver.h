/*
 * servo_driver.h
 *
 *  Created on: Jan 10, 2026
 *      Author: dungchi
 */

#ifndef INC_SERVO_DRIVER_H_
#define INC_SERVO_DRIVER_H_

#include <stdint.h>
void Servo_Init_Start(void);
void Servo_Set_Angle(uint8_t channel, float angle);

#endif /* INC_SERVO_DRIVER_H_ */

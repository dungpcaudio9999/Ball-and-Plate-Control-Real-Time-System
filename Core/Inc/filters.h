/*
 * filters.h
 *
 *  Created on: Jan 10, 2026
 *      Author: dungchi
 */

#ifndef INC_FILTERS_H_
#define INC_FILTERS_H_

void Filter_Complementary(float accel_angle, float gyro_rate, float dt, float *out_angle);
void Filter_EMA(float current, float *filtered, float alpha);

#endif /* INC_FILTERS_H_ */

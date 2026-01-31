/*
 * storage.h
 *
 *  Created on: Jan 10, 2026
 *      Author: dungchi
 */

#ifndef INC_STORAGE_H_
#define INC_STORAGE_H_
#include "global.h"

// Hàm nạp tham số cho 4 bộ PID (2 trục X, 2 trục Y)
void Storage_Load_PID(PID_Config_t *pPos_X, PID_Config_t *pPos_Y,
                      PID_Config_t *pAng_X, PID_Config_t *pAng_Y);

#endif /* INC_STORAGE_H_ */

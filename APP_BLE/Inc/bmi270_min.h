/*
 * bmi270_min.h
 *
 *  Created on: Oct 29, 2026
 *      Author: danielpd
 */

#ifndef INC_BMI270_MIN_H_
#define INC_BMI270_MIN_H_

#include "main.h"

HAL_StatusTypeDef BMI270_Init(void);
HAL_StatusTypeDef BMI270_Read(int16_t data[6]);   /* ax, ay, az, gx, gy, gz (raw LSB) */

#endif /* INC_BMI270_MIN_H_ */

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
#define BMI270_FIFO_MAX_FRAMES 4U          /* per call; normal is 1-2 at 400 Hz / 4 ms */
extern volatile uint32_t bmi270_fifo_flushes;
uint8_t BMI270_ReadFifo(int16_t out[][6], uint8_t max_frames);

#endif /* INC_BMI270_MIN_H_ */

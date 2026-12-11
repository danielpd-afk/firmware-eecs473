/*
 * globals.h
 *
 *  Created on: Oct 28, 2026
 *      Author: danielpd
 */

#ifndef SRC_GLOBALS_H_
#define SRC_GLOBALS_H_

#include <stdint.h>

extern volatile uint16_t fsr_readings[11];
extern volatile int16_t imu_readings[6];
extern volatile uint16_t vbat_mv;
extern volatile uint8_t  batt_level;
#define LEFT_SHOE 0      /* 0 = build for the right shoe, 1 = build for the left shoe */
#endif /* SRC_GLOBALS_H_ */

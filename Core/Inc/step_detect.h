#ifndef STEP_DETECT_H
#define STEP_DETECT_H
#include <stdint.h>

extern volatile uint32_t fsr_total;        // summed load above resting values
extern volatile uint32_t step_count;       // foot-down events
extern volatile uint32_t last_contact_ms;  // length of the last press
extern volatile uint32_t stride_time_ms;   // time between the last two foot-downs (same foot)
extern volatile uint32_t cadence_spm;      // steps per minute (both feet); 0 = not moving
extern volatile uint32_t bout_time_ms;     // current/last continuous walk: first step -> latest step
extern volatile uint32_t moving_time_ms;   // total time spent moving since power-up
extern volatile uint16_t impact_peak_cg;   // peak |accel| in first 150 ms after foot-down, centi-g (100 = 1 g)
extern volatile uint16_t swing_peak_dps;   // peak |gyro| while the foot was in the air, deg/s
extern volatile int16_t strike_angle_ddeg;   // foot pitch at landing, 0.1 deg; + = toes up (heel strike), - = forefoot
extern volatile uint16_t stride_len_cm;      // last valid stride length (same foot), cm
extern volatile uint32_t distance_cm;        // sum of valid strides since power-up, cm
extern volatile int16_t  mount_tilt_ddeg;    // learned board pitch when the foot is flat, 0.1 deg

uint8_t step_foot_on_ground(void);   // 1 = foot on ground, 0 = in the air
uint16_t fsr_to_decinewtons(uint8_t i, uint16_t raw);   // in custom_app.c: raw ADC -> 0.1 N, 0xFFFF = failed read


void step_detect_update(const volatile uint16_t *fsr, uint32_t now_ms);
void step_detect_imu(const volatile int16_t *imu, uint32_t now_ms);   // call right after step_detect_update()

#endif

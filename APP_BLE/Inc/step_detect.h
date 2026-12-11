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

uint8_t step_foot_on_ground(void);   // 1 = foot on ground, 0 = in the air

void step_detect_update(const volatile uint16_t *fsr, uint32_t now_ms);

#endif

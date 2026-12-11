/*
 * step_detect.c
 *
 *  Created on: Nov 3, 2026
 *      Author: danielpd
 */



#include "step_detect.h"
#include "globals.h"
#include <math.h>

#define IMPACT_WINDOW_MS 150U    // look for the impact peak this long after foot-down
#define ACC_LSB_PER_G    2048U   // BMI270 at +-16 g (use 8192 if range is left at +-4 g)
#define GYR_LSB_PER_DPS  16.384f   // BMI270 at +-2000 dps

#define FLAT_GYRO_DPS     40.0f    // |gyro| below this while on the ground = foot flat -> pitch reset to 0
#define STILL_GYRO_DPS    5.0f     // |gyro| below this = truly still -> learn gyro offset
#define STRIKE_LEAD       8        // latch the pitch from this many samples (20 ms) before FSR contact
#define IMU_DT_S          0.0025f  // one FIFO sample at 400 Hz ODR
#define BIAS_K            (IMU_DT_S / 0.5f)   // gyro bias time constant 0.5 s  (= 0.005)
#define TILT_K            (IMU_DT_S / 0.2f)   // mount tilt time constant 0.2 s (= 0.0125)

#define STRIKE_MAX_DEG    70.0f    // |strike angle| above this is impossible -> ignore it
#define SWING_MAX_MS      1500U    // swing longer than this = gyro-only too long -> ignore strike
#define ANCHOR_TOL        3.0f     // accept samples within this of the calmest score (keeps refreshing while standing)
#define G_MS2             9.81f
#define DEG2RAD           0.01745329f
#define RAD2DEG           57.2957795f
#define STRIDE_MIN_S      0.25f    // shorter = not a real stride
#define STRIDE_MAX_S      2.5f     // longer = foot held up / stopped
#define STRIDE_MIN_M      0.20f
#define STRIDE_MAX_M      4.00f
#define STRIDE_MAX_YAW    30.0f    // turned more than this during the stride -> reject
/* Board mounting: direction of each chip axis in the shoe frame (x forward, y up, z outward).
   +1 = same direction, -1 = reversed. The product of the three must be +1. */
#define RIGHT_SHOE (!LEFT_SHOE)  // left shoe: pitch-rate sign mirrored
#if LEFT_SHOE
#define SX  (-1)   /* chip +x points backward (board turned 180 deg to sit on the outer side) */
#define SY  (-1)   /* chip +y points down    */
#define SZ  (-1)   /* chip +z points inward  */
#else
#define SX  ( 1)   /* chip +x points forward */
#define SY  (-1)   /* chip +y points down    */
#define SZ  (-1)   /* chip +z points inward  */
#endif



#define NUM_FSR      11 // number of FSRs of one insole, straightforward
#define ON_THRESH_DN   1000U   // 100.0 N total = foot down
#define OFF_THRESH_DN  900U   // 90.0 N total = foot up (must stay above the in-shoe resting load, ~7 N)
#define MAX_STRIDE_MS 3000U   // longer gap = user stopped, not a stride
#define FLAT_ZONE_DN  600U   // 60 N on the heel AND on the ball = foot flat (heel rests at 15-25 N unloaded)

volatile uint32_t fsr_total, step_count, last_contact_ms;
volatile uint32_t stride_time_ms, cadence_spm;



//these two static variables act as memory between each 4 ms run, tells us when foot contact is made
static uint8_t  in_contact; // 0 = foot's off the ground, 1 = foot's on the ground
static uint32_t contact_start; // saves the moment/timestamp the foot was pressed down
static uint8_t  foot_flat_fsr;   // 1 while heel (0-2) and ball (5-7) are both loaded
static uint8_t  tilt_ready;      // 1 once the mounting tilt has been learned from a flat foot

//these two meant to calculate stride time
static uint32_t last_strike_ms;     // time of the previous foot-down
static uint8_t  have_last_strike;   // 0 until the first foot-down happens, so goes 0, 1, 1, 1...

//these variables calculate the duration of your run or walk
// bout time is time from first step to last continuous step.
// moving_time is all of these added up excluding when you're standing still
volatile uint32_t bout_time_ms, moving_time_ms;
static uint8_t  moving;          // 1 while in a walk/run, 0 once standing still
static uint32_t bout_start_ms;   // foot-down time of the walk's first step

volatile uint16_t impact_peak_cg;
static uint32_t   win_max2;      // largest |a|^2 (raw LSB^2) seen in the current window
static uint8_t    win_open;      // 1 while a window is being tracked

volatile uint16_t swing_peak_dps;
static uint32_t   swing_max2;    // largest |gyro|^2 seen while the foot has been up

volatile int16_t strike_angle_ddeg;
static float     pitch_deg;                     // integrated foot pitch since the last foot-flat
static float     gz_bias_dps;                   // gyro z offset, learned while still
static float     pitch_hist[STRIKE_LEAD + 1];   // recent pitch values, [0] = newest
static float    stance_best = 1e9f;   // calmest score seen this stance (lower = calmer)
static uint8_t  stance_anchored;      // 1 once pitch was set from gravity during the last stance
static uint32_t toe_off_ms;           // when the foot last left the ground
static float wrap180(float a) { while (a > 180.0f) a -= 360.0f; while (a < -180.0f) a += 360.0f; return a; }

static uint8_t   was_contact;

volatile uint16_t stride_len_cm;
volatile uint32_t distance_cm;
volatile int16_t  mount_tilt_ddeg;
static float      mount_tilt_deg;   // board pitch when the foot is flat (from gravity)
static float      vel_f, pos_f;     // forward velocity (m/s) and position (m) since last foot-flat
static float      seg_t;            // seconds since last foot-flat
static float      yaw_deg;          // rotation about vertical since last foot-flat
static uint8_t    seg_active;       // 1 once the foot has left foot-flat


uint8_t step_foot_on_ground(void) { return in_contact; }

void step_detect_update(const volatile uint16_t *fsr, uint32_t now_ms)
{
	// 1st step: total force, plus heel and ball zones, in 0.1 N
	  uint32_t total = 0, heel = 0, ball = 0;
	  for (int i = 0; i < NUM_FSR; i++) {
	    uint16_t f = fsr_to_decinewtons((uint8_t)i, fsr[i]);
	    if (f == 0xFFFFU) continue;                 // skip failed reads
	    total += f;
	    if (i <= 2)                 heel += f;      // sensors 0-2: heel
	    else if (i >= 5 && i <= 7)  ball += f;      // sensors 5-7: ball of the foot
	  }
	  fsr_total = total;
	  foot_flat_fsr = (heel >= FLAT_ZONE_DN && ball >= FLAT_ZONE_DN);

 // 3rd step: update & take timestamp and add to total step count when foot is down
  if (!in_contact && total > ON_THRESH_DN) {
    in_contact = 1;
    contact_start = now_ms;
    step_count++;

	  // Calculate cadence here
	  if (have_last_strike){ // if the first footdown has happened
		  uint32_t stride = now_ms - last_strike_ms;
		  if (stride <= MAX_STRIDE_MS){
			  stride_time_ms = stride;
			  cadence_spm = (120000U + stride / 2) / stride; // + stride/2 rounds to nearest
	          moving_time_ms += stride; // only real strides count as moving time
		  }// if stride <= MAX...
		  else {
			  cadence_spm = 0;
		  } // else
	  } // if (have_laststrike)
	  last_strike_ms = now_ms;
	  have_last_strike = 1; // from now on, there will always be a "previous" step (we're not at the very first step)

      if (!moving) {                         // first step after standing still: start stopwatch
        moving = 1;
        bout_start_ms = contact_start;
      }
      bout_time_ms = contact_start - bout_start_ms;   // current stopwatch. asks, "how long have we been walking since we started"?

  } // if we were previously (in_contact = 0) and the total of ADCs is above ON_THRESH
  else if (in_contact && total < OFF_THRESH_DN) {        //    foot up
    in_contact = 0;
    last_contact_ms = now_ms - contact_start;
  } // else if we were previously (in_contact = 1) and the ADCs are no longer pressed

  // if you're standing still, the cadence drops to 0 instead of freezing at the last value
  if (have_last_strike && (now_ms - last_strike_ms) > MAX_STRIDE_MS) {
	  cadence_spm = 0;
	  moving = 0; // stop the stopwatch. bout_time_ms keeps its final value
  }
} // step_detect_update()

// Impact peak: track the biggest accel magnitude in the IMPACT_WINDOW_MS after
// the FSRs report foot-down, then latch it. Reads whatever BMI270_Read() last gave us.
void step_detect_imu(const volatile int16_t *imu, uint32_t now_ms)
{
  int32_t ax = SX * imu[0], ay = SY * imu[1], az = SZ * imu[2];   /* rotate into the shoe frame */
  int32_t gx = SX * imu[3], gy = SY * imu[4], gz = SZ * imu[5];   /* gyro axes turn the same way */
  uint32_t amag2 = (uint32_t)(ax * ax + ay * ay + az * az);
  uint32_t gmag2 = (uint32_t)(gx * gx + gy * gy + gz * gz);


  if (in_contact && (now_ms - contact_start) <= IMPACT_WINDOW_MS) { //run in 150ms
    if (amag2 > win_max2) win_max2 = amag2;
    win_open = 1;
  }
  else if (win_open) {       //run after 150ms
    float g = sqrtf((float)win_max2) / (float)ACC_LSB_PER_G;
    impact_peak_cg = (uint16_t)(g * 100.0f + 0.5f);
    win_max2 = 0;
    win_open = 0;
  }


  if (!in_contact) {       //run while foot is swinging
    if (gmag2 > swing_max2) swing_max2 = gmag2;
  }
  else if (swing_max2 != 0) {         //run when foot is in contact
    float dps = sqrtf((float)swing_max2) / GYR_LSB_PER_DPS;
    swing_peak_dps = (uint16_t)(dps + 0.5f);
    swing_max2 = 0;
  }


  const float dt = IMU_DT_S;               /* FIFO samples are exactly 1/ODR apart */

  float gz_dps = (float)gz / GYR_LSB_PER_DPS;
#if !RIGHT_SHOE
  gz_dps = -gz_dps;
#endif
  float gy_dps   = (float)gy / GYR_LSB_PER_DPS;
  float gmag_dps = sqrtf((float)gmag2) / GYR_LSB_PER_DPS;

  /* Foot flat = on the ground and not rotating.
     When heel + ball FSRs are wired, replace this line with the heel+ball / quietest-sample version. */
  /* Planted = on the ground and not rotating (flat OR on tiptoes). Used for the stride reset below. */
  uint8_t flat = (in_contact && gmag_dps < FLAT_GYRO_DPS);
  float a_g  = sqrtf((float)amag2) / (float)ACC_LSB_PER_G;
  float tilt = atan2f((float)ax, (float)ay) * RAD2DEG;          /* board angle vs. level, from gravity */

  pitch_deg += (gz_dps - gz_bias_dps) * dt;                      /* integrate pitch rate (always) */

  if (flat) {
    if (gmag_dps < STILL_GYRO_DPS) {                             /* truly still */
        gz_bias_dps += (gz_dps - gz_bias_dps) * BIAS_K;            /* learn gyro offset */         /* learn gyro offset (4 ms rate) */
      if (foot_flat_fsr && a_g > 0.95f && a_g < 1.05f) {         /* heel AND ball loaded: really flat */
        if (!tilt_ready) { mount_tilt_deg = tilt; tilt_ready = 1; }
        else mount_tilt_deg += wrap180(tilt - mount_tilt_deg) * TILT_K;
        mount_tilt_ddeg = (int16_t)(mount_tilt_deg * 10.0f);
      }
    }
    if (!tilt_ready) {
      pitch_deg = 0.0f;                                          /* no flat reference yet */
    }
    else if (a_g > 0.85f && a_g < 1.15f) {                       /* gravity-only sample */
      float score = fabsf(a_g - 1.0f) * 100.0f + gmag_dps;       /* lower = calmer = gravity angle trustworthy */
      if (score <= stance_best + ANCHOR_TOL) {                   /* calmest (or nearly) sample of this stance */
        if (score < stance_best) stance_best = score;
        pitch_deg = wrap180(tilt - mount_tilt_deg);              /* SET pitch to the true angle vs ground */
        stance_anchored = 1;
      }
    }
  }
  pitch_deg = wrap180(pitch_deg);                                /* wrap, never stick at +-180 */

  for (int i = STRIKE_LEAD; i > 0; i--) pitch_hist[i] = pitch_hist[i - 1];
  pitch_hist[0] = pitch_deg;

  if (!in_contact && was_contact) toe_off_ms = now_ms;           /* foot just left the ground */

  if (in_contact && !was_contact) {                              /* first sample of a new foot-down */
    float a = pitch_hist[STRIKE_LEAD];                           /* angle 20 ms before the FSR fired */
    if (tilt_ready && stance_anchored &&                         /* last stance gave a true reference */
        (now_ms - toe_off_ms) <= SWING_MAX_MS &&                 /* gyro-only for a short time only */
        fabsf(a) <= STRIKE_MAX_DEG) {                            /* physically possible */
      a *= 10.0f;
      strike_angle_ddeg = (int16_t)(a + (a >= 0.0f ? 0.5f : -0.5f));
    }                                                            /* else: keep the previous value */
    stance_best = 1e9f;                                          /* new stance: search for its calmest sample */
    stance_anchored = 0;
  }
  was_contact = in_contact;

  if (flat) {
    if (seg_active) {                                              /* stride just ended */
      float stride_m = pos_f - vel_f * seg_t * 0.5f;               /* remove linear velocity drift */
      if (seg_t >= STRIDE_MIN_S && seg_t <= STRIDE_MAX_S &&
          fabsf(yaw_deg) <= STRIDE_MAX_YAW &&
          stride_m >= STRIDE_MIN_M && stride_m <= STRIDE_MAX_M) {
        uint16_t cm = (uint16_t)(stride_m * 100.0f + 0.5f);
        stride_len_cm = cm;
        distance_cm  += cm;
      }
      seg_active = 0;
    }
    vel_f = 0.0f;  pos_f = 0.0f;  seg_t = 0.0f;  yaw_deg = 0.0f;    /* zero-velocity update */
  }
  else {
    float th  = (mount_tilt_deg + pitch_deg) * DEG2RAD;           /* board pitch vs. ground */
    float axg = (float)ax / (float)ACC_LSB_PER_G;
    float ayg = (float)ay / (float)ACC_LSB_PER_G;
    float a_fwd = (axg * cosf(th) - ayg * sinf(th)) * G_MS2;      /* forward accel, gravity removed */

    float v_new = vel_f + a_fwd * dt;
    pos_f  += 0.5f * (vel_f + v_new) * dt;                         /* trapezoidal integration */
    vel_f   = v_new;
    seg_t  += dt;
    yaw_deg += gy_dps * dt;
    seg_active = 1;
  }
}

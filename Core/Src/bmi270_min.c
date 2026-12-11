/*
 * bmi270_min.c
 *
 *  Created on: Oct 29, 2026
 *      Author: danielpd
 */


#include "bmi270_min.h"
#include "cmsis_os.h"

extern I2C_HandleTypeDef hi2c1;
extern const uint8_t bmi270_config_file[8192];

#define BMI270_ADDR        (0x68U << 1)   /* SDO low; use 0x69 if SDO is tied high */
#define BMI270_TIMEOUT_MS  10U

#define REG_CHIP_ID        0x00U
#define REG_DATA_8         0x0CU          /* ACC_X_LSB; 12 bytes = acc xyz + gyr xyz */
#define REG_INTERNAL_STAT  0x21U
#define REG_ACC_CONF       0x40U
#define REG_ACC_RANGE      0x41U
#define REG_GYR_CONF       0x42U
#define REG_GYR_RANGE      0x43U
#define REG_INIT_CTRL      0x59U
#define REG_INIT_DATA      0x5EU
#define REG_PWR_CONF       0x7CU
#define REG_PWR_CTRL       0x7DU
#define REG_CMD            0x7EU
#define REG_FIFO_LENGTH_0  0x24U          /* 14-bit byte count, LSB first */
#define REG_FIFO_DATA      0x26U
#define REG_FIFO_DOWNS     0x45U
#define REG_FIFO_CONFIG_0  0x48U
#define REG_FIFO_CONFIG_1  0x49U

#define FIFO_FRAME_LEN     12U            /* headerless frame: gyr xyz, then acc xyz */
#define FIFO_BACKLOG_MAX   16U            /* more than this waiting (40 ms) = we fell behind -> flush */

volatile uint32_t bmi270_fifo_flushes;   /* debug: should stay 0 */


#define BMI270_CHIP_ID     0x24U

static HAL_StatusTypeDef wr(uint8_t reg, uint8_t val)
{
  return HAL_I2C_Mem_Write(&hi2c1, BMI270_ADDR, reg, I2C_MEMADD_SIZE_8BIT, &val, 1, BMI270_TIMEOUT_MS);
}

static HAL_StatusTypeDef rd(uint8_t reg, uint8_t *buf, uint16_t len)
{
  return HAL_I2C_Mem_Read(&hi2c1, BMI270_ADDR, reg, I2C_MEMADD_SIZE_8BIT, buf, len, BMI270_TIMEOUT_MS);
}

/* Must be called from a task (uses osDelay). Takes ~250 ms, mostly the 8 KB upload. */
HAL_StatusTypeDef BMI270_Init(void)
{
  uint8_t v = 0;

  if (rd(REG_CHIP_ID, &v, 1) != HAL_OK || v != BMI270_CHIP_ID) return HAL_ERROR;

  if (wr(REG_CMD, 0xB6) != HAL_OK) return HAL_ERROR;          /* soft reset */
  osDelay(3);

  if (wr(REG_PWR_CONF, 0x00) != HAL_OK) return HAL_ERROR;     /* advanced power save off */
  osDelay(2);                                                 /* >= 450 us */

  if (wr(REG_INIT_CTRL, 0x00) != HAL_OK) return HAL_ERROR;
  /* Streamed straight from flash, no RAM copy of the blob */
  if (HAL_I2C_Mem_Write(&hi2c1, BMI270_ADDR, REG_INIT_DATA, I2C_MEMADD_SIZE_8BIT,
                        (uint8_t *)bmi270_config_file, sizeof(bmi270_config_file), 1000) != HAL_OK)
    return HAL_ERROR;
  if (wr(REG_INIT_CTRL, 0x01) != HAL_OK) return HAL_ERROR;

  osDelay(25);                                                /* datasheet: >= 20 ms */
  if (rd(REG_INTERNAL_STAT, &v, 1) != HAL_OK || (v & 0x0FU) != 0x01U) return HAL_ERROR;

  /* 400 Hz ODR so every 4 ms read gets a fresh sample */
  if (wr(REG_ACC_CONF,  0xAA) != HAL_OK) return HAL_ERROR;    /* perf mode, normal BW, 400 Hz */
  if (wr(REG_ACC_RANGE, 0x03) != HAL_OK) return HAL_ERROR;    /* +-4 g */
  if (wr(REG_GYR_CONF,  0xEA) != HAL_OK) return HAL_ERROR;    /* perf mode, normal BW, 400 Hz */
  if (wr(REG_GYR_RANGE, 0x00) != HAL_OK) return HAL_ERROR;    /* +-2000 dps */
  if (wr(REG_PWR_CTRL,  0x06) != HAL_OK) return HAL_ERROR;    /* acc + gyr enabled */
  if (wr(REG_FIFO_DOWNS,    0x88) != HAL_OK) return HAL_ERROR;  /* filtered data, no downsampling */
  if (wr(REG_FIFO_CONFIG_0, 0x00) != HAL_OK) return HAL_ERROR;  /* stream mode, no sensortime */
  if (wr(REG_FIFO_CONFIG_1, 0xC0) != HAL_OK) return HAL_ERROR;  /* acc + gyr, headerless */
  osDelay(50);                                                  /* gyro start-up ~45 ms */
  if (wr(REG_CMD, 0xB0) != HAL_OK) return HAL_ERROR;            /* flush start-up samples */
  return HAL_OK;
}

HAL_StatusTypeDef BMI270_Read(int16_t data[6])
{
  uint8_t raw[12];

  if (rd(REG_DATA_8, raw, sizeof(raw)) != HAL_OK) return HAL_ERROR;
  for (int i = 0; i < 6; i++)
  {
    data[i] = (int16_t)(raw[2 * i] | (raw[2 * i + 1] << 8));
  }
  return HAL_OK;
}

/* Reads up to max_frames samples, oldest first. Returns how many (0 = none / error). */
uint8_t BMI270_ReadFifo(int16_t out[][6], uint8_t max_frames)
{
  uint8_t len[2];
  static uint8_t raw[BMI270_FIFO_MAX_FRAMES * FIFO_FRAME_LEN];

  if (max_frames > BMI270_FIFO_MAX_FRAMES) max_frames = BMI270_FIFO_MAX_FRAMES;
  if (rd(REG_FIFO_LENGTH_0, len, 2) != HAL_OK) return 0;

  uint16_t frames = (uint16_t)(((len[1] & 0x3FU) << 8) | len[0]) / FIFO_FRAME_LEN;
  if (frames == 0U) return 0;
  if (frames > FIFO_BACKLOG_MAX) {                 /* too old to line up with the FSRs */
    wr(REG_CMD, 0xB0);
    bmi270_fifo_flushes++;
    return 0;
  }
  if (frames > max_frames) frames = max_frames;    /* rest is read next loop */

  if (rd(REG_FIFO_DATA, raw, (uint16_t)(frames * FIFO_FRAME_LEN)) != HAL_OK) return 0;

  uint8_t n = 0;
  for (uint16_t f = 0; f < frames; f++) {
    const uint8_t *p = &raw[f * FIFO_FRAME_LEN];
    int16_t v[6];
    for (int i = 0; i < 6; i++) v[i] = (int16_t)(p[2 * i] | (p[2 * i + 1] << 8));
    if (v[0] == INT16_MIN && v[3] == INT16_MIN) continue;   /* 0x8000 = empty filler */
    out[n][0] = v[3]; out[n][1] = v[4]; out[n][2] = v[5];   /* acc x y z */
    out[n][3] = v[0]; out[n][4] = v[1]; out[n][5] = v[2];   /* gyr x y z */
    n++;
  }
  return n;
}

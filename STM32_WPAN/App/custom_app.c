/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file    App/custom_app.c
 * @author  MCD Application Team
 * @brief   Custom Example Application (Server) - FreeRTOS version
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "app_common.h"
#include "dbg_trace.h"
#include "ble.h"
#include "custom_app.h"
#include "custom_stm.h"
#include "cmsis_os.h"


/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "globals.h"
#include "step_detect.h"
#include "math.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
typedef struct
{
	/* sensService */
	uint8_t               Senssendchar_Notification_Status;
	/* USER CODE BEGIN CUSTOM_APP_Context_t */

	/* USER CODE END CUSTOM_APP_Context_t */

	uint16_t              ConnectionHandle;
} Custom_App_Context_t;

/* USER CODE BEGIN PTD */
typedef struct {
  float    a, b;        /* power law: force = a * ADC^b, used when n == 0 */
  float    ext;         /* table: 0.1 N per count above the last point */
  uint8_t  n;           /* number of table points; 0 = use the power law */
  uint16_t adc[16];     /* table: ADC counts, rising */
  uint16_t dN[16];      /* table: force at each point, 0.1 N */
} fsr_cal_t;
/* USER CODE END PTD */

/* Private defines ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macros -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/**
 * START of Section BLE_APP_CONTEXT
 */

static Custom_App_Context_t Custom_App_Context;

/**
 * END of Section BLE_APP_CONTEXT
 */

uint8_t UpdateCharData[512];
uint8_t NotifyCharData[50]; /* = SizeSenssendchar in custom_stm.c; RAM is tight on WB1M */
uint16_t Connection_Handle;

osThreadId_t CustomAppProcessId;

const osThreadAttr_t CustomAppProcess_attr = {
		.name = CFG_CUSTOM_APP_PROCESS_NAME,
		.attr_bits = CFG_CUSTOM_APP_PROCESS_ATTR_BITS,
		.cb_mem = CFG_CUSTOM_APP_PROCESS_CB_MEM,
		.cb_size = CFG_CUSTOM_APP_PROCESS_CB_SIZE,
		.stack_mem = CFG_CUSTOM_APP_PROCESS_STACK_MEM,
		.priority = CFG_CUSTOM_APP_PROCESS_PRIORITY,
		.stack_size = CFG_CUSTOM_APP_PROCESS_STACK_SIZE
};

/* USER CODE BEGIN PV */
#if LEFT_SHOE   /* shoe 2 */
static const fsr_cal_t fsr_cal[11] = {
  /* 0: 300 N */ { 0.0f, 0.0f, 7.555f, 16, { 0, 57, 322, 900, 1577, 2419, 2947, 3242, 3369, 3490, 3528, 3594, 3648, 3691, 3727, 3757 }, { 0, 51, 106, 202, 303, 505, 754, 999, 1251, 1503, 1751, 2000, 2250, 2500, 2750, 3000 } },
  /* 1: 100 N */ { 0.0f, 0.0f, 2.935f, 12, { 0, 433, 1055, 1638, 1995, 2509, 2747, 2906, 2980, 3053, 3113, 3151 }, { 0, 52, 103, 155, 203, 303, 402, 501, 599, 705, 848, 998 } },
  /* 2: 100 N */ { 0.0f, 0.0f, 2.418f, 12, { 0, 1041, 1806, 2137, 2395, 2603, 2765, 2890, 2989, 3060, 3133, 3183 }, { 0, 52, 102, 153, 208, 303, 404, 502, 607, 701, 851, 1002 } },
  /* 3: 100 N */ { 0.0f, 0.0f, 2.032f, 12, { 0, 596, 1296, 1754, 2043, 2444, 2613, 2812, 2925, 3018, 3106, 3162 }, { 0, 53, 100, 153, 206, 303, 407, 503, 606, 704, 849, 1002 } },
  /* 4: 100 N */ { 0.0f, 0.0f, 1.966f, 12, { 0, 627, 1146, 1505, 1786, 2221, 2488, 2639, 2761, 2865, 2959, 3012 }, { 0, 51, 101, 152, 200, 301, 400, 504, 603, 704, 845, 1002 } },
  /* 5: 300 N */ { 0.0f, 0.0f, 8.321f, 16, { 0, 4, 51, 639, 1440, 2408, 3012, 3254, 3333, 3398, 3449, 3503, 3547, 3585, 3617, 3645 }, { 0, 56, 102, 206, 310, 508, 753, 1002, 1250, 1499, 1753, 2000, 2250, 2500, 2750, 3000 } },
  /* 6: 300 N */ { 0.0f, 0.0f, 9.242f, 16, { 0, 19, 640, 1472, 2246, 2760, 3124, 3344, 3450, 3518, 3584, 3635, 3677, 3712, 3741, 3766 }, { 0, 51, 103, 199, 304, 507, 756, 1001, 1253, 1508, 1754, 2000, 2250, 2500, 2750, 3000 } },
  /* 7: 300 N */ { 0.0f, 0.0f, 7.125f, 16, { 0, 108, 126, 498, 1326, 2350, 2880, 3152, 3275, 3362, 3408, 3472, 3526, 3570, 3608, 3640 }, { 0, 51, 103, 204, 303, 506, 754, 1001, 1249, 1504, 1754, 2000, 2250, 2500, 2750, 3000 } },
  /* 8: 100 N */ { 0.0f, 0.0f, 1.746f, 11, { 0, 1296, 1554, 2009, 2349, 2552, 2724, 2857, 2970, 3065, 3139 }, { 0, 102, 150, 202, 304, 400, 501, 603, 706, 850, 1003 } },
  /* 9: 100 N */ { 0.0f, 0.0f, 2.973f, 12, { 0, 1321, 1912, 2328, 2529, 2805, 2993, 3109, 3197, 3258, 3313, 3360 }, { 0, 53, 101, 154, 201, 303, 407, 502, 598, 702, 851, 1006 } },
  /* 10: 100 N */ { 0.0f, 0.0f, 1.297f, 12, { 0, 333, 1290, 1530, 1793, 2147, 2396, 2554, 2703, 2814, 2951, 3042 }, { 0, 54, 103, 152, 204, 300, 406, 498, 604, 700, 848, 1000 } },
};
#else           /* shoe 1 */
static const fsr_cal_t fsr_cal[11] = {
  /* 0: 300 N */ { 0.0f, 0.0f, 7.135f, 16, { 0, 3, 101, 567, 1297, 2377, 2866, 3131, 3244, 3346, 3424, 3490, 3544, 3589, 3626, 3659 }, { 0, 53, 103, 203, 303, 509, 756, 1006, 1249, 1504, 1750, 2000, 2250, 2500, 2750, 3000 } },
  /* 1: 100 N */ { 0.0f, 0.0f, 4.008f, 12, { 3, 489, 1396, 1997, 2395, 2754, 2910, 3046, 3133, 3191, 3236, 3264 }, { 0, 51, 102, 152, 200, 306, 402, 500, 602, 704, 852, 1002 } },
  /* 2: 100 N */ { 0.0f, 0.0f, 2.981f, 12, { 4, 413, 1177, 1799, 2174, 2537, 2734, 2884, 2968, 3021, 3095, 3112 }, { 0, 50, 102, 151, 201, 303, 393, 504, 605, 701, 854, 1008 } },
  /* 3: 100 N */ { 0.0f, 0.0f, 2.704f, 12, { 3, 903, 1753, 2106, 2417, 2681, 2862, 2989, 3087, 3159, 3233, 3263 }, { 0, 51, 105, 152, 205, 303, 402, 500, 603, 701, 850, 999 } },
  /* 4: 100 N */ { 0.0f, 0.0f, 3.296f, 12, { 2, 969, 1666, 2187, 2438, 2728, 2960, 3084, 3181, 3239, 3299, 3327 }, { 0, 51, 104, 151, 201, 304, 401, 501, 602, 703, 850, 1007 } },
  /* 5: 300 N */ { 0.0f, 0.0f, 6.565f, 16, { 0, 109, 257, 555, 1088, 2089, 2794, 3089, 3289, 3390, 3456, 3533, 3593, 3642, 3683, 3718 }, { 0, 50, 101, 203, 304, 502, 749, 990, 1250, 1502, 1748, 2000, 2250, 2500, 2750, 3000 } },
  /* 6: 300 N */ { 0.0f, 0.0f, 5.942f, 16, { 0, 3, 91, 732, 1359, 2217, 2659, 2887, 3060, 3197, 3284, 3362, 3425, 3478, 3523, 3562 }, { 0, 51, 103, 201, 301, 503, 748, 1004, 1252, 1506, 1751, 2000, 2250, 2500, 2750, 3000 } },
  /* 7: 300 N */ { 0.0f, 0.0f, 7.234f, 16, { 0, 10, 40, 285, 882, 2170, 2920, 3188, 3345, 3429, 3459, 3527, 3581, 3625, 3662, 3694 }, { 0, 49, 104, 201, 302, 504, 751, 1003, 1253, 1504, 1747, 2000, 2250, 2500, 2750, 3000 } },
  /* 8: 100 N */ { 0.0f, 0.0f, 1.999f, 12, { 2, 502, 1491, 1981, 2279, 2593, 2824, 2962, 3062, 3131, 3232, 3270 }, { 0, 51, 104, 151, 205, 301, 406, 498, 602, 702, 850, 999 } },
  /* 9: 100 N */ { 0.0f, 0.0f, 2.120f, 12, { 2, 724, 1565, 1937, 2209, 2535, 2729, 2888, 3023, 3092, 3185, 3226 }, { 0, 51, 100, 152, 204, 297, 401, 502, 602, 703, 850, 1002 } },
  /* 10: 100 N */ { 0.0f, 0.0f, 1.748f, 12, { 2, 562, 1452, 1822, 2090, 2437, 2616, 2770, 2892, 2977, 3094, 3137 }, { 0, 52, 100, 151, 204, 307, 403, 500, 602, 700, 849, 1000 } },
};
#endif
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
static void CustomAppProcess(void *argument);
static void Custom_Send_Sensor_Notification(void);

/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Functions Definition ------------------------------------------------------*/
void Custom_STM_App_Notification(Custom_STM_App_Notification_evt_t *pNotification)
{
	/* USER CODE BEGIN CUSTOM_STM_App_Notification_1 */

	/* USER CODE END CUSTOM_STM_App_Notification_1 */
	switch (pNotification->Custom_Evt_Opcode)
	{
	/* USER CODE BEGIN CUSTOM_STM_App_Notification_Custom_Evt_Opcode */

	/* USER CODE END CUSTOM_STM_App_Notification_Custom_Evt_Opcode */

	/* sensService */
	case CUSTOM_STM_SENSCHAR_WRITE_EVT:
		/* USER CODE BEGIN CUSTOM_STM_SENSCHAR_WRITE_EVT */

		if(pNotification->DataTransfered.pPayload[0] == 'H')
		{
			//HAL_TIM_Base_Start(&htim2);
			HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, 1);
		}
		if(pNotification->DataTransfered.pPayload[0] == 'A')
		{
			//HAL_TIM_Base_Stop(&htim2);
			HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, 0);
		}

		/* USER CODE END CUSTOM_STM_SENSCHAR_WRITE_EVT */
		break;

	case CUSTOM_STM_SENSSENDCHAR_NOTIFY_ENABLED_EVT:
		/* USER CODE BEGIN CUSTOM_STM_SENSSENDCHAR_NOTIFY_ENABLED_EVT */
		Custom_App_Context.Senssendchar_Notification_Status = 1;
		//HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, 1);

		/* USER CODE END CUSTOM_STM_SENSSENDCHAR_NOTIFY_ENABLED_EVT */
		break;

	case CUSTOM_STM_SENSSENDCHAR_NOTIFY_DISABLED_EVT:
		/* USER CODE BEGIN CUSTOM_STM_SENSSENDCHAR_NOTIFY_DISABLED_EVT */
		Custom_App_Context.Senssendchar_Notification_Status = 0;
		//HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, 0);

		/* USER CODE END CUSTOM_STM_SENSSENDCHAR_NOTIFY_DISABLED_EVT */
		break;

	case CUSTOM_STM_NOTIFICATION_COMPLETE_EVT:
		/* USER CODE BEGIN CUSTOM_STM_NOTIFICATION_COMPLETE_EVT */

		/* USER CODE END CUSTOM_STM_NOTIFICATION_COMPLETE_EVT */
		break;

	default:
		/* USER CODE BEGIN CUSTOM_STM_App_Notification_default */

		/* USER CODE END CUSTOM_STM_App_Notification_default */
		break;
	}
	/* USER CODE BEGIN CUSTOM_STM_App_Notification_2 */

	/* USER CODE END CUSTOM_STM_App_Notification_2 */
	return;
}

void Custom_APP_Notification(Custom_App_ConnHandle_Not_evt_t *pNotification)
{
	/* USER CODE BEGIN CUSTOM_APP_Notification_1 */

	/* USER CODE END CUSTOM_APP_Notification_1 */

	switch (pNotification->Custom_Evt_Opcode)
	{
	/* USER CODE BEGIN CUSTOM_APP_Notification_Custom_Evt_Opcode */

	/* USER CODE END CUSTOM_APP_Notification_Custom_Evt_Opcode */
	case CUSTOM_CONN_HANDLE_EVT:
		/* USER CODE BEGIN CUSTOM_CONN_HANDLE_EVT */
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, 1);

		/* USER CODE END CUSTOM_CONN_HANDLE_EVT */
		break;

	case CUSTOM_DISCON_HANDLE_EVT:
		/* USER CODE BEGIN CUSTOM_DISCON_HANDLE_EVT */
		Custom_App_Context.Senssendchar_Notification_Status = 0;
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, 0);
		/* USER CODE END CUSTOM_DISCON_HANDLE_EVT */
		break;

	default:
		/* USER CODE BEGIN CUSTOM_APP_Notification_default */

		/* USER CODE END CUSTOM_APP_Notification_default */
		break;
	}

	/* USER CODE BEGIN CUSTOM_APP_Notification_2 */

	/* USER CODE END CUSTOM_APP_Notification_2 */

	return;
}

void Custom_APP_Init(void)
{
	Custom_App_Context.Senssendchar_Notification_Status = 0;
	CustomAppProcessId = osThreadNew(CustomAppProcess, NULL, &CustomAppProcess_attr);
	/* USER CODE BEGIN CUSTOM_APP_Init */

	/* USER CODE END CUSTOM_APP_Init */
	return;
}

/* USER CODE BEGIN FD */

/* USER CODE END FD */

/*************************************************************
 *
 * LOCAL FUNCTIONS
 *
 *************************************************************/
static void CustomAppProcess(void *argument)
{
	UNUSED(argument);

	for(;;)
	{
		osThreadFlagsWait(1, osFlagsWaitAny, osWaitForever);
		Custom_Send_Sensor_Notification();
	}
}

/* USER CODE BEGIN FD_LOCAL_FUNCTIONS */


 uint16_t fsr_to_decinewtons(uint8_t i, uint16_t raw)
{
	if (raw > 4095U) return 0xFFFFU;                  /* failed read: pass the marker on */
	const fsr_cal_t *c = &fsr_cal[i];
	float d;
	if (c->n == 0U) {                                 /* power law */
		if (raw == 0U) return 0U;
		d = c->a * powf((float)raw, c->b) * 10.0f;
	} else if (raw <= c->adc[0]) {                    /* at or below the no-load reading */
		return 0U;
	} else if (raw > c->adc[c->n - 1U]) {             /* above the last point: trend of the top 3 points */
		d = (float)c->dN[c->n - 1U] + (float)(raw - c->adc[c->n - 1U]) * c->ext;
	} else {                                          /* inside the table: straight line between points */
		uint8_t k = 1U;
		while (raw > c->adc[k]) k++;
		d = (float)c->dN[k - 1U] + (float)(raw - c->adc[k - 1U])
		    * ((float)c->dN[k] - (float)c->dN[k - 1U])
		    / (float)(c->adc[k] - c->adc[k - 1U]);
	}
	d += 0.5f;
	if (d < 0.0f) return 0U;
	if (d > 65534.0f) d = 65534.0f;                   /* 0xFFFF stays reserved for failed reads */
	return (uint16_t)d;
}

uint8_t TestCounter = 0;
static void Custom_Send_Sensor_Notification(void)
{
	if (Custom_App_Context.Senssendchar_Notification_Status)
	{
		/* USER CODE BEGIN Custom_Send_Sensor_Notification_1 */

		for (uint8_t i = 0; i < 11U; i++)   /* bytes 0-21: force per sensor, 0.1 N units */
			{
				uint16_t f = fsr_to_decinewtons(i, fsr_readings[i]);
				NotifyCharData[2 * i]     = (uint8_t)(f >> 8);
				NotifyCharData[2 * i + 1] = (uint8_t)(f);
			}
	    NotifyCharData[22] = (uint8_t)(stride_len_cm >> 8);
	    NotifyCharData[23] = (uint8_t)(stride_len_cm);
	    NotifyCharData[24] = (uint8_t)((distance_cm / 10U) >> 8);        /* decimetres, 0.1 m */
	    NotifyCharData[25] = (uint8_t)(distance_cm / 10U);
	    NotifyCharData[26] = (uint8_t)((uint16_t)mount_tilt_ddeg >> 8);
	    NotifyCharData[27] = (uint8_t)(mount_tilt_ddeg);
	    NotifyCharData[28] = (uint8_t)(impact_peak_cg >> 8);
		NotifyCharData[29] = (uint8_t)(impact_peak_cg);
	    NotifyCharData[30] = (uint8_t)(swing_peak_dps >> 8);
	    NotifyCharData[31] = (uint8_t)(swing_peak_dps);
	    NotifyCharData[32] = (uint8_t)((uint16_t)strike_angle_ddeg >> 8);
	    NotifyCharData[33] = (uint8_t)(strike_angle_ddeg);
	    NotifyCharData[34] = (uint8_t)(step_count >> 24);
		NotifyCharData[35] = (uint8_t)(step_count >> 16);
		NotifyCharData[36] = (uint8_t)(step_count >> 8);
		NotifyCharData[37] = (uint8_t)(step_count);
		NotifyCharData[38] = (uint8_t)(last_contact_ms >> 24);
		NotifyCharData[39] = (uint8_t)(last_contact_ms >> 16);
		NotifyCharData[40] = (uint8_t)(last_contact_ms >> 8);
		NotifyCharData[41] = (uint8_t)(last_contact_ms);
		NotifyCharData[42] = batt_level;                     /* battery level 1-4, 0 = not read yet */
		NotifyCharData[43] = 0U;                             /* spare */
		NotifyCharData[44] = (uint8_t)(cadence_spm >> 8);    /* cadence, steps/min (uint16 now) */
		NotifyCharData[45] = (uint8_t)(cadence_spm);

//		NotifyCharData[22] = ((imu_readings[0] >> 8) & (0x00FF));
//		NotifyCharData[23] = (imu_readings[0] & 0x00FF);
//		NotifyCharData[24] = ((imu_readings[1] >> 8) & (0x00FF));
//		NotifyCharData[25] = (imu_readings[1] & 0x00FF);
//		NotifyCharData[26] = ((imu_readings[2] >> 8) & (0x00FF));
//		NotifyCharData[27] = (imu_readings[2] & 0x00FF);





		/* USER CODE END Custom_Send_Sensor_Notification_1 */

		Custom_STM_App_Update_Char_Variable_Length(CUSTOM_STM_SENSSENDCHAR, (uint8_t *)NotifyCharData, 46);
	}
}

void BLE_Send_Sensor_Action(void)
{
	osThreadFlagsSet(CustomAppProcessId, 1);
}

/* USER CODE END FD_LOCAL_FUNCTIONS */

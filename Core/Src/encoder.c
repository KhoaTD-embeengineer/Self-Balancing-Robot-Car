/*
 * encoder.c
 *
 *  Created on: Nov 26, 2026
 *      Author: Galaxy no Lax
 */

#include "encoder.h"
#include "stm32f4xx_hal.h"

extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;

volatile uint32_t count;          // peroid between 2 read times
// absolute encoder data
int16_t leftCount;
int16_t rightCount;

int32_t leftTotal;
int32_t rightTotal;

// velocity and displacement in [m] and [m/s]
float velocityLeft;
float velocityRight;

float displacementLeft;
float displacementRight;

static int16_t oldLeftEncoder;
static int16_t oldRightEncoder;

void configMotorEncoder(void)
{
	HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);
	HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);

	__HAL_TIM_SET_COUNTER(&htim4, 0);
	__HAL_TIM_SET_COUNTER(&htim3, 0);

	oldLeftEncoder  = 0;
	oldRightEncoder = 0;
	leftCount = rightCount = 0;
	leftTotal = rightTotal = 0;
	velocityLeft = velocityRight = 0.0f;
	displacementLeft = displacementRight = 0.0f;
	count = 0;
}


void Encoder_Update(float dt, float *speed_l, float *speed_r)
{
	static float acc_t = 0.0f;
	static int32_t acc_l = 0;
	static int32_t acc_r = 0;

	if (dt > 0.0f && dt < 0.1f)
	{
		// read new value
		int16_t leftEncoder  = (int16_t)__HAL_TIM_GET_COUNTER(&htim4);
		int16_t rightEncoder = (int16_t)__HAL_TIM_GET_COUNTER(&htim3);

		// compute difference (int16 tu xu ly tran bo dem)
		leftCount  =  (int16_t)(leftEncoder  - oldLeftEncoder);
		rightCount = -(int16_t)(rightEncoder - oldRightEncoder);   /* dao dau neu banh phai dem nguoc */

		oldLeftEncoder  = leftEncoder;
		oldRightEncoder = rightEncoder;

		// update totals
		leftTotal  += leftCount;
		rightTotal += rightCount;

		// compute displacement in readable format
		displacementLeft  = leftTotal  * SCALING_FACTOR;
		displacementRight = rightTotal * SCALING_FACTOR;

		// compute velocity over a window of 1/SAMPLE_FREQ seconds
		acc_t += dt;
		acc_l += leftCount;
		acc_r += rightCount;

		if (acc_t >= 1.0f / SAMPLE_FREQ)
		{
			velocityLeft  = acc_l * SCALING_FACTOR / acc_t;
			velocityRight = acc_r * SCALING_FACTOR / acc_t;
			count = (uint32_t)(acc_t * 1000.0f);

			acc_t = 0.0f;
			acc_l = 0;
			acc_r = 0;
		}
	}

	*speed_l = velocityLeft;
	*speed_r = velocityRight;
}

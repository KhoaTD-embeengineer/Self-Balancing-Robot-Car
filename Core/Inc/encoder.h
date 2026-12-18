/*
 * encoder.h
 *
 *  Created on: Nov 26, 2026
 *      Author: Galaxy no Lax
 */

#ifndef INC_ENCODER_H_
#define INC_ENCODER_H_

#include "stm32f4xx.h"


#define SAMPLE_FREQ 10 //Hz
// 2*pi*0.065/(4*330)
#define SCALING_FACTOR 0.00015469964


extern volatile uint32_t count; // the interval between last read encoder

// direct readings from encoder
extern int16_t leftCount;
extern int32_t leftTotal;
extern int16_t rightCount;
extern int32_t rightTotal;


// velocity and displacement in [m] and [m/s]
extern float velocityLeft;
extern float velocityRight;

extern float displacementLeft;
extern float displacementRight;


void configMotorEncoder(void);
void Encoder_Update(float dt, float *speed_l, float *speed_r);



#endif /* INC_ENCODER_H_ */

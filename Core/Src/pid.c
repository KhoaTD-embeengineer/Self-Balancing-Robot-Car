/*
 * pid.c
 *
 *  Created on: Nov 26, 2026
 *      Author: Galaxy no Lax
 */


#include "pid.h"
#include <math.h>

void PIDController_Reset(PIDController *controller)
{
    controller->proportional = 0.0f;
    controller->integral     = 0.0f;
    controller->derivative   = 0.0f;
    controller->prev_error   = 0.0f;
    controller->motor_output = 0.0f;
}

/* Initialize all calculated controller variables to zero. */
void PIDController_Init(PIDController *controller,float kp,float ki,float kd,float dt,float integral_limit, float output_limit)
{
    controller->kp = kp;
    controller->ki = ki;
    controller->kd = kd;

    controller->sampling_time  = dt;
    controller->integral_limit = integral_limit;
    controller->output_limit   = output_limit;

    PIDController_Reset(controller);
}
/* Calculate all Proportional, Integral, and Derivative values based on
   set pitch angle and IMU reading every loop. */
void PIDController_Update(PIDController *controller, float setpoint, float gyro, float angle, float dt)
{
	// Error from current IMU reading and set pitch angle
	if (dt <= 0.0f || dt > 0.05f)	dt = controller->sampling_time;
	float error = setpoint - angle;

		// Compute proportional
	float proportional = controller->kp * error;
	controller->proportional = proportional;

	// Compute derivative
	controller->derivative = -gyro;
	float derivative = controller->kd * controller->derivative;

	// Compute integral
	float integral_candidate = controller->integral + error * dt;
	if (integral_candidate > controller->integral_limit)
		integral_candidate = controller->integral_limit;
	if (integral_candidate < -controller->integral_limit)
		integral_candidate = -controller->integral_limit;

	float integral = controller->ki * integral_candidate;

	float output = proportional + integral + derivative;

	/* Output Clamping */
	float output_clamped = output;
	if (output_clamped > controller->output_limit)
		output_clamped = controller->output_limit;
	if (output_clamped < -controller->output_limit)
		output_clamped = -controller->output_limit;

	// Anti Windup
	int saturated = (output_clamped != output);
	int pushing_further = saturated &&
			((output > 0 && controller->ki * error > 0) ||
			 (output < 0 && controller->ki * error < 0));

	if (!pushing_further)
		controller->integral = integral_candidate;

	controller->motor_output = output_clamped;

	// Store current error as previous
	controller->prev_error = error;
}

/*
 * pid.h
 *
 *  Created on: Nov 26, 2026
 *      Author: Galaxy no Lax
 */

#ifndef INC_PID_H_
#define INC_PID_H_

/* Struct containing variables for the PID controller */
typedef struct
{
	// User-defined
	float sampling_time; // cycle of get setting variable from IMU
	float kp;
	float ki;
	float kd;

	float proportional;
	float integral;
	float derivative;
	float prev_error;
	//controller output
	float motor_output;

	float integral_limit;
	float output_limit;
} PIDController;

/* Controller functions */
void PIDController_Init(PIDController *controller,float kp,float ki,float kd,float dt,float integral_limit, float output_limit);
// gyro = gryo-y axiss and angle = pitch = KalmanAngleY
void PIDController_Update(PIDController *controller, float setpoint, float gyro, float angle, float dt);

// Reset when fallen
void PIDController_Reset(PIDController * controller);
#endif /* INC_PID_H_ */

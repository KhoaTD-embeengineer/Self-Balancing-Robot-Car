/*
 * motor.h
 *
 *  Created on: Nov 26, 2026
 *      Author: Admin
 */

#ifndef INC_MOTOR_H_
#define INC_MOTOR_H_

#include <stdint.h>

typedef enum
{
  MOTOR_LEFT  = 0,
  MOTOR_RIGHT = 1
} motor_id_t;

// pct = percent
uint8_t motor_init(void);

void    motor_set(float left_pct, float right_pct);
void    motor_set_wheel(motor_id_t id, float pct);
void    motor_stop(void);
void    motor_get(float *left_pct, float *right_pct);


#endif /* INC_MOTOR_H_ */

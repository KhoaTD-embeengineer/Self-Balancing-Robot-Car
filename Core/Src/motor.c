/*
 * motor.c
 *
 *  Created on: Nov 26, 2026
 *      Author:Galaxy no Lax
 */

#include "stm32f4xx_hal.h"
#include <stddef.h>
#include "motor.h"


#ifndef MOTOR_TIM_HANDLE
#define MOTOR_TIM_HANDLE      htim1
#endif

#ifndef MOTOR_L_RPWM_CH
#define MOTOR_L_RPWM_CH       TIM_CHANNEL_4
#endif
#ifndef MOTOR_L_LPWM_CH
#define MOTOR_L_LPWM_CH       TIM_CHANNEL_3
#endif
#ifndef MOTOR_R_RPWM_CH
#define MOTOR_R_RPWM_CH       TIM_CHANNEL_1
#endif
#ifndef MOTOR_R_LPWM_CH
#define MOTOR_R_LPWM_CH       TIM_CHANNEL_2
#endif


#ifndef MOTOR_L_INVERT
#define MOTOR_L_INVERT        0
#endif
#ifndef MOTOR_R_INVERT
#define MOTOR_R_INVERT        1
#endif


#ifndef MOTOR_DEADBAND_PCT
#define MOTOR_DEADBAND_PCT    0.0f
#endif

#ifndef MOTOR_L_DEADBAND_PCT
#define MOTOR_L_DEADBAND_PCT  MOTOR_DEADBAND_PCT
#endif
#ifndef MOTOR_R_DEADBAND_PCT
#define MOTOR_R_DEADBAND_PCT  MOTOR_DEADBAND_PCT
#endif


#ifndef MOTOR_L_SCALE
#define MOTOR_L_SCALE         1.0f
#endif
#ifndef MOTOR_R_SCALE
#define MOTOR_R_SCALE         1.0f
#endif

#ifndef MOTOR_KNEE_PCT
#define MOTOR_KNEE_PCT        0.0f
#endif


#ifndef MOTOR_ZERO_EPS_PCT
#define MOTOR_ZERO_EPS_PCT    0.05f
#endif


#ifndef MOTOR_MAX_PCT
#define MOTOR_MAX_PCT         95.0f
#endif


extern TIM_HandleTypeDef MOTOR_TIM_HANDLE;

#define MOTOR_MIN_PERIOD      100u

static float s_cmd_left  = 0.0f;
static float s_cmd_right = 0.0f;

static float sanitize(float pct)
{
  if (!(pct == pct))     return 0.0f;
  if (pct >  100.0f)     return  100.0f;
  if (pct < -100.0f)     return -100.0f;
  return pct;
}


static float shape(float pct, float deadband_pct, float scale)
{
  float scaled = pct * scale;
  float a = (scaled < 0.0f) ? -scaled : scaled;
  float out;

  if (a < MOTOR_ZERO_EPS_PCT)
    return 0.0f;

  if (deadband_pct <= 0.0f)
  {
    out = a;
  }
  else if ((MOTOR_KNEE_PCT > 0.0f) && (a < MOTOR_KNEE_PCT))
  {
    out = deadband_pct * (a / MOTOR_KNEE_PCT);
  }
  else
  {
    float knee = (MOTOR_KNEE_PCT > 0.0f && MOTOR_KNEE_PCT < 100.0f) ? MOTOR_KNEE_PCT : 0.0f;
    float db   = (deadband_pct < 99.0f) ? deadband_pct : 99.0f;
    out = db + (a - knee) * (100.0f - db) / (100.0f - knee);
  }

  if (out > MOTOR_MAX_PCT) out = MOTOR_MAX_PCT;

  return (scaled < 0.0f) ? -out : out;
}


static uint32_t pct_to_compare(float pct_abs)
{
  float period = (float)(__HAL_TIM_GET_AUTORELOAD(&MOTOR_TIM_HANDLE) + 1u);
  float c = pct_abs * 0.01f * period + 0.5f;

  if (c < 0.0f)   c = 0.0f;
  if (c > period) c = period;
  return (uint32_t)c;
}


static void write_bridge(uint32_t ch_rpwm, uint32_t ch_lpwm, float pct)
{
  float    a   = (pct < 0.0f) ? -pct : pct;
  uint32_t cmp = pct_to_compare(a);

  if (pct >= 0.0f)
  {
    __HAL_TIM_SET_COMPARE(&MOTOR_TIM_HANDLE, ch_lpwm, 0u);
    __HAL_TIM_SET_COMPARE(&MOTOR_TIM_HANDLE, ch_rpwm, cmp);
  }
  else
  {
    __HAL_TIM_SET_COMPARE(&MOTOR_TIM_HANDLE, ch_rpwm, 0u);
    __HAL_TIM_SET_COMPARE(&MOTOR_TIM_HANDLE, ch_lpwm, cmp);
  }
}

/* ---------- API ---------- */

uint8_t motor_init(void)
{
  s_cmd_left  = 0.0f;
  s_cmd_right = 0.0f;

  if ((__HAL_TIM_GET_AUTORELOAD(&MOTOR_TIM_HANDLE) + 1u) < MOTOR_MIN_PERIOD)
    return 0;


  __HAL_TIM_SET_COMPARE(&MOTOR_TIM_HANDLE, MOTOR_L_RPWM_CH, 0u);
  __HAL_TIM_SET_COMPARE(&MOTOR_TIM_HANDLE, MOTOR_L_LPWM_CH, 0u);
  __HAL_TIM_SET_COMPARE(&MOTOR_TIM_HANDLE, MOTOR_R_RPWM_CH, 0u);
  __HAL_TIM_SET_COMPARE(&MOTOR_TIM_HANDLE, MOTOR_R_LPWM_CH, 0u);

  uint8_t ok = 1u;
  if (HAL_TIM_PWM_Start(&MOTOR_TIM_HANDLE, MOTOR_L_RPWM_CH) != HAL_OK) ok = 0u;
  if (HAL_TIM_PWM_Start(&MOTOR_TIM_HANDLE, MOTOR_L_LPWM_CH) != HAL_OK) ok = 0u;
  if (HAL_TIM_PWM_Start(&MOTOR_TIM_HANDLE, MOTOR_R_RPWM_CH) != HAL_OK) ok = 0u;
  if (HAL_TIM_PWM_Start(&MOTOR_TIM_HANDLE, MOTOR_R_LPWM_CH) != HAL_OK) ok = 0u;
  return ok;
}

void motor_set_wheel(motor_id_t id, float pct)
{
  pct = sanitize(pct);

  if (id == MOTOR_LEFT)
  {
    float out = shape(pct, MOTOR_L_DEADBAND_PCT, MOTOR_L_SCALE);
    s_cmd_left = pct;
    if (MOTOR_L_INVERT) out = -out;
    write_bridge(MOTOR_L_RPWM_CH, MOTOR_L_LPWM_CH, out);
  }
  else
  {
    float out = shape(pct, MOTOR_R_DEADBAND_PCT, MOTOR_R_SCALE);
    s_cmd_right = pct;
    if (MOTOR_R_INVERT) out = -out;
    write_bridge(MOTOR_R_RPWM_CH, MOTOR_R_LPWM_CH, out);
  }
}

void motor_set(float left_pct, float right_pct)
{
  motor_set_wheel(MOTOR_LEFT,  left_pct);
  motor_set_wheel(MOTOR_RIGHT, right_pct);
}

void motor_stop(void)
{
  motor_set(0.0f, 0.0f);
}

void motor_get(float *left_pct, float *right_pct)
{
  if (left_pct  != NULL) *left_pct  = s_cmd_left;
  if (right_pct != NULL) *right_pct = s_cmd_right;
}

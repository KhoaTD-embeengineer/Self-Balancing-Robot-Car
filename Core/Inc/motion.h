#ifndef INC_MOTION_H_
#define INC_MOTION_H_

#include <stdint.h>



/* ======================= 1) GIỮ HƯỚNG ======================= */
#ifndef MOTION_YAW_ENABLE
#define MOTION_YAW_ENABLE        1
#endif


#ifndef MOTION_YAW_SIGN
#define MOTION_YAW_SIGN          1.0f
#endif


#ifndef MOTION_YAW_K
#define MOTION_YAW_KP            2.0f
#endif
#ifndef MOTION_YAW_KI
#define MOTION_YAW_KI            0.4f
#endif
#ifndef MOTION_YAW_KD
#define MOTION_YAW_KD            0.1f
#endif
#ifndef MOTION_YAW_OUT_LIMIT
#define MOTION_YAW_OUT_LIMIT     12.0f
#endif
#ifndef MOTION_YAW_I_LIMIT
#define MOTION_YAW_I_LIMIT       6.0f
#endif
#ifndef MOTION_YAW_DEADBAND_DEG
#define MOTION_YAW_DEADBAND_DEG  0.3f
#endif


#ifndef MOTION_YAW_SETTLE_S
#define MOTION_YAW_SETTLE_S      0.25f
#endif
#ifndef MOTION_YAW_LOCK_RATE_DPS
#define MOTION_YAW_LOCK_RATE_DPS 20.0f
#endif
#ifndef MOTION_YAW_CMD_EPS
#define MOTION_YAW_CMD_EPS       0.4f
#endif


#ifndef MOTION_YAW_FAULT_DEG
#define MOTION_YAW_FAULT_DEG     60.0f
#endif


#ifndef MOTION_OUT_LIMIT_PCT
#define MOTION_OUT_LIMIT_PCT     95.0f
#endif

/* ======================= 2) ĐO TỐC ĐỘ (tùy chọn) ======================= */
#ifndef MOTION_FAST_SPEED
#define MOTION_FAST_SPEED        0
#endif
#ifndef MOTION_SPEED_WINDOW_TICKS
#define MOTION_SPEED_WINDOW_TICKS 20
#endif
#if (MOTION_SPEED_WINDOW_TICKS < 2) || (MOTION_SPEED_WINDOW_TICKS > 64)
#error "MOTION_SPEED_WINDOW_TICKS must be in 2..64"
#endif



#ifndef MOTION_PITCH_COMP
#define MOTION_PITCH_COMP        1.0f
#endif


#ifndef MOTION_ENC_RADIUS_M
#define MOTION_ENC_RADIUS_M      0.0325f
#endif
#ifndef MOTION_ENC_METERS_PER_COUNT
#define MOTION_ENC_METERS_PER_COUNT 0.00015469964f
#endif

#ifndef MOTION_PITCH_RATE_SIGN
#define MOTION_PITCH_RATE_SIGN   (-1.0f)
#endif

/* ======================= API ======================= */
void  Motion_Init(void);


void  Motion_SpeedUpdate(float dt, int16_t cnt_l, int16_t cnt_r, float gyro_y_dps,
                         float *v_l, float *v_r);


float Motion_YawUpdate(float dt, float gyro_z_dps, float user_turn_pct, uint8_t armed);


float Motion_LimitTurn(float balance_out, float turn);


float   Motion_GetYawDeg(void);
float   Motion_GetYawErrDeg(void);
uint8_t Motion_YawIsLocked(void);
uint8_t Motion_YawFaultTake(void);

#endif /* INC_MOTION_H_ */

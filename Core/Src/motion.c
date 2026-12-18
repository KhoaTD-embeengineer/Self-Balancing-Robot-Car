#include "motion.h"
#include <math.h>
#include <stddef.h>

#define MOTION_NOMINAL_DT   0.005f
#define MOTION_DEG2RAD      0.017453292519943295f



/* ----------------------------- giữ hướng ----------------------------- */
static float   s_heading   = 0.0f;
static float   s_target    = 0.0f;
static float   s_int       = 0.0f;
static float   s_settle_t  = 0.0f;
static uint8_t s_locked    = 0U;
static uint8_t s_fault     = 0U;
static uint8_t s_fault_evt = 0U;
static float   s_err_last  = 0.0f;

static float clampf(float x, float lo, float hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static void yaw_reset(void)
{
    s_heading  = 0.0f;
    s_target   = 0.0f;
    s_int      = 0.0f;
    s_settle_t = MOTION_YAW_SETTLE_S;
    s_locked   = 1U;
    s_fault    = 0U;
    s_err_last = 0.0f;
}

/* ----------------------------- đo tốc độ ----------------------------- */
#if MOTION_FAST_SPEED
static float   s_wl[MOTION_SPEED_WINDOW_TICKS];
static float   s_wr[MOTION_SPEED_WINDOW_TICKS];
static float   s_wdt[MOTION_SPEED_WINDOW_TICKS];
static uint8_t s_wi = 0U;
#endif

void Motion_Init(void)
{
    yaw_reset();
    s_fault_evt = 0U;
#if MOTION_FAST_SPEED
    for (uint8_t i = 0U; i < (uint8_t)MOTION_SPEED_WINDOW_TICKS; i++)
    {
        s_wl[i]  = 0.0f;
        s_wr[i]  = 0.0f;
        s_wdt[i] = MOTION_NOMINAL_DT;
    }
    s_wi = 0U;
#endif
}

void Motion_SpeedUpdate(float dt, int16_t cnt_l, int16_t cnt_r, float gyro_y_dps,
                        float *v_l, float *v_r)
{
#if MOTION_FAST_SPEED
    if (!(dt > 0.0f) || (dt > 0.1f))
    {
        dt = MOTION_NOMINAL_DT;
    }
    if (!isfinite(gyro_y_dps))
    {
        gyro_y_dps = 0.0f;
    }

    const float comp = MOTION_PITCH_COMP * MOTION_PITCH_RATE_SIGN *
                       (gyro_y_dps * MOTION_DEG2RAD) * dt *
                       (MOTION_ENC_RADIUS_M / MOTION_ENC_METERS_PER_COUNT);

    s_wl[s_wi]  = (float)cnt_l + comp;
    s_wr[s_wi]  = (float)cnt_r + comp;
    s_wdt[s_wi] = dt;
    s_wi = (uint8_t)((s_wi + 1U) % (uint8_t)MOTION_SPEED_WINDOW_TICKS);


    float sl = 0.0f, sr = 0.0f, sd = 0.0f;
    for (uint8_t i = 0U; i < (uint8_t)MOTION_SPEED_WINDOW_TICKS; i++)
    {
        sl += s_wl[i];
        sr += s_wr[i];
        sd += s_wdt[i];
    }

    if ((v_l != NULL) && (v_r != NULL) && (sd > 0.0f))
    {
        *v_l = sl * MOTION_ENC_METERS_PER_COUNT / sd;
        *v_r = sr * MOTION_ENC_METERS_PER_COUNT / sd;
    }
#else
    (void)dt; (void)cnt_l; (void)cnt_r; (void)gyro_y_dps; (void)v_l; (void)v_r;
#endif
}

/* ----------------------------- giữ hướng ----------------------------- */
float Motion_YawUpdate(float dt, float gyro_z_dps, float user_turn_pct, uint8_t armed)
{
#if !MOTION_YAW_ENABLE
    (void)dt; (void)gyro_z_dps; (void)user_turn_pct; (void)armed;
    return 0.0f;
#else
    float rate, e, e_db, out, i_cand, i_max, out_c;

    if (!(dt > 0.0f) || (dt > 0.1f))
    {
        dt = MOTION_NOMINAL_DT;
    }

    if (armed == 0U)
    {
        yaw_reset();
        return 0.0f;
    }

    if (!isfinite(gyro_z_dps))
    {
        gyro_z_dps = 0.0f;
    }


    rate = MOTION_YAW_SIGN * gyro_z_dps;

    s_heading += rate * dt;
    s_heading  = clampf(s_heading, -4.0f * MOTION_YAW_FAULT_DEG, 4.0f * MOTION_YAW_FAULT_DEG);

    if (s_fault != 0U)
    {
        s_err_last = s_target - s_heading;
        return 0.0f;
    }


    if (fabsf(user_turn_pct) > MOTION_YAW_CMD_EPS)
    {
        s_target   = s_heading;
        s_int      = 0.0f;
        s_settle_t = 0.0f;
        s_locked   = 0U;
        s_err_last = 0.0f;
        return 0.0f;
    }


    if (s_locked == 0U)
    {
        s_settle_t += dt;
        s_target    = s_heading;
        s_int       = 0.0f;
        s_err_last  = 0.0f;
        if ((s_settle_t >= MOTION_YAW_SETTLE_S) && (fabsf(rate) < MOTION_YAW_LOCK_RATE_DPS))
        {
            s_locked = 1U;
        }
        return clampf(-MOTION_YAW_KD * rate, -MOTION_YAW_OUT_LIMIT, MOTION_YAW_OUT_LIMIT);
    }


    e = s_target - s_heading;
    s_err_last = e;

    if (fabsf(e) > MOTION_YAW_FAULT_DEG)
    {
        s_fault     = 1U;
        s_fault_evt = 1U;
        s_int       = 0.0f;
        return 0.0f;
    }

    if (e > MOTION_YAW_DEADBAND_DEG)       e_db = e - MOTION_YAW_DEADBAND_DEG;
    else if (e < -MOTION_YAW_DEADBAND_DEG) e_db = e + MOTION_YAW_DEADBAND_DEG;
    else                                   e_db = 0.0f;

    i_cand = s_int + e_db * dt;
    if (MOTION_YAW_KI > 0.0f)
    {
        i_max  = MOTION_YAW_I_LIMIT / MOTION_YAW_KI;
        i_cand = clampf(i_cand, -i_max, i_max);
    }

    out   = (MOTION_YAW_KP * e_db) + (MOTION_YAW_KI * i_cand) - (MOTION_YAW_KD * rate);
    out_c = clampf(out, -MOTION_YAW_OUT_LIMIT, MOTION_YAW_OUT_LIMIT);


    if (!((out != out_c) && (((out > 0.0f) && (e_db > 0.0f)) || ((out < 0.0f) && (e_db < 0.0f)))))
    {
        s_int = i_cand;
    }

    return out_c;
#endif
}

float Motion_LimitTurn(float balance_out, float turn)
{
    float room = MOTION_OUT_LIMIT_PCT - fabsf(balance_out);
    if (!isfinite(turn))
    {
        return 0.0f;
    }
    if (room < 0.0f)
    {
        room = 0.0f;
    }
    return clampf(turn, -room, room);
}

float   Motion_GetYawDeg(void)     { return s_heading;  }
float   Motion_GetYawErrDeg(void)  { return s_err_last; }
uint8_t Motion_YawIsLocked(void)   { return ((s_locked != 0U) && (s_fault == 0U)) ? 1U : 0U; }

uint8_t Motion_YawFaultTake(void)
{
    uint8_t f = s_fault_evt;
    s_fault_evt = 0U;
    return f;
}

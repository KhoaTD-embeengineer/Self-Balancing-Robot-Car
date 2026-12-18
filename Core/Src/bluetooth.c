/*
 * bluetooth.c
 *
 *  Created on: Nov 30, 2026
 *      Author: KHOA
 */
#include "bluetooth.h"
#include "stm32f4xx_hal.h"
#include <math.h>


#ifndef BT_SPEED_SCURVE
#define BT_SPEED_SCURVE         1
#endif
#ifndef BT_SPEED_JERK_MPS3
#define BT_SPEED_JERK_MPS3      (8.0f * BT_SPEED_RAMP_MPS2)
#endif


static volatile int8_t   s_fwd         = 0;
static volatile int8_t   s_turn        = 0;
static volatile uint32_t s_cmd_tick    = 0U;
static volatile float    s_scale       = BT_DEFAULT_SPEED_SCALE;

static float    s_speed_out   = 0.0f;
static float    s_acc         = 0.0f;
static float    s_turn_out    = 0.0f;

static volatile uint8_t  s_last_char   = 0U;
static volatile uint32_t s_rx_count    = 0U;

typedef struct
{
    char   ch;
    int8_t fwd;
    int8_t turn;
} bt_map_t;

static const bt_map_t s_map[] =
{
    { (char)BT_CH_FORWARD,      +1,  0 },
    { (char)BT_CH_BACKWARD,     -1,  0 },
    { (char)BT_CH_LEFT,          0, -1 },
    { (char)BT_CH_RIGHT,         0, +1 },
    { (char)BT_CH_FWD_LEFT,     +1, -1 },
    { (char)BT_CH_FWD_RIGHT,    +1, +1 },
    { (char)BT_CH_BACK_LEFT,    -1, -1 },
    { (char)BT_CH_BACK_RIGHT,   -1, +1 },
    { (char)BT_CH_STOP,          0,  0 },
    { (char)BT_CH_FORWARD_ALT,  +1,  0 },
    { (char)BT_CH_BACKWARD_ALT, -1,  0 },
    { (char)BT_CH_LEFT_ALT,      0, -1 },
    { (char)BT_CH_RIGHT_ALT,     0, +1 },
    { (char)BT_CH_STOP_ALT,      0,  0 },
};

#define BT_MAP_COUNT (sizeof(s_map) / sizeof(s_map[0]))

static char to_upper(char c)
{
#if BT_CASE_INSENSITIVE
    if ((c >= 'a') && (c <= 'z')) return (char)(c - ('a' - 'A'));
#endif
    return c;
}

static float slew(float cur, float target, float max_step)
{
    if (target > cur + max_step) return cur + max_step;
    if (target < cur - max_step) return cur - max_step;
    return target;
}

void Bluetooth_Init(void)
{
    s_fwd       = 0;
    s_turn      = 0;
    s_cmd_tick  = HAL_GetTick();
    s_scale     = BT_DEFAULT_SPEED_SCALE;
    s_speed_out = 0.0f;
    s_acc       = 0.0f;
    s_turn_out  = 0.0f;
    s_last_char = 0U;
    s_rx_count  = 0U;
}

uint8_t Bluetooth_FeedByte(uint8_t ch)
{
    char c = (char)ch;

    if ((c == '\r') || (c == '\n'))
    {
        return 0U;
    }

    s_last_char = ch;
    s_rx_count++;


    if ((c == 'X') || (c == 'x'))
    {
        s_fwd  = 0;
        s_turn = 0;
        return 0U;
    }

    {
        char cu = to_upper(c);
        uint32_t i;

        for (i = 0U; i < BT_MAP_COUNT; i++)
        {
            if ((s_map[i].ch != 0) && (to_upper(s_map[i].ch) == cu))
            {
                s_fwd      = s_map[i].fwd;
                s_turn     = s_map[i].turn;
                s_cmd_tick = HAL_GetTick();
                return 1U;
            }
        }
    }

#if BT_USE_SPEED_DIGITS
    if ((c >= '0') && (c <= '9'))
    {
        s_scale = (float)(c - '0') * 0.1f;
        return 1U;
    }
    if ((c == 'q') || (c == 'Q'))
    {
        s_scale = 1.0f;
        return 1U;
    }
#endif

    return 0U;
}

void Bluetooth_Update(float dt, uint8_t armed)
{
    float step;
    float tgt_speed;
    float tgt_turn;

    if (!(dt > 0.0f) || (dt > 0.1f))
    {
        dt = 0.005f;
    }

    if (armed == 0U)
    {
        s_fwd       = 0;
        s_turn      = 0;
        s_speed_out = 0.0f;
        s_acc       = 0.0f;
        s_turn_out  = 0.0f;
        return;
    }

#if (BT_CMD_TIMEOUT_MS > 0U)
    if (((s_fwd != 0) || (s_turn != 0)) &&
        ((HAL_GetTick() - s_cmd_tick) > BT_CMD_TIMEOUT_MS))
    {
        s_fwd  = 0;
        s_turn = 0;
    }
#endif

    tgt_speed = (float)s_fwd  * BT_MAX_SPEED_MPS * s_scale;
    tgt_turn  = (float)s_turn * BT_MAX_TURN_PCT  * s_scale * BT_TURN_SIGN;

#if BT_SPEED_SCURVE
    {
        const float e     = tgt_speed - s_speed_out;
        float       a_des = sqrtf(2.0f * BT_SPEED_JERK_MPS3 * ((e >= 0.0f) ? e : -e)) * 0.8f;

        if (a_des > BT_SPEED_RAMP_MPS2) a_des = BT_SPEED_RAMP_MPS2;
        if (e < 0.0f)                   a_des = -a_des;

        s_acc       = slew(s_acc, a_des, BT_SPEED_JERK_MPS3 * dt);
        s_speed_out = s_speed_out + s_acc * dt;


        if (((tgt_speed - s_speed_out) < 0.0005f) && ((tgt_speed - s_speed_out) > -0.0005f) &&
            (s_acc < 0.01f) && (s_acc > -0.01f))
        {
            s_speed_out = tgt_speed;
            s_acc       = 0.0f;
        }
    }
#else
    step        = BT_SPEED_RAMP_MPS2 * dt;
    s_speed_out = slew(s_speed_out, tgt_speed, step);
#endif

    step        = BT_TURN_RAMP_PCTPS * dt;
    s_turn_out  = slew(s_turn_out, tgt_turn, step);
}

float Bluetooth_GetSpeedSetpoint(void) { return s_speed_out; }
float Bluetooth_GetTurnPct(void)       { return s_turn_out;  }

uint8_t  Bluetooth_GetLastChar(void)       { return s_last_char; }
uint32_t Bluetooth_GetRxCount(void)        { return s_rx_count;  }
uint8_t  Bluetooth_IsCommandActive(void)   { return ((s_fwd != 0) || (s_turn != 0)) ? 1U : 0U; }


#ifndef INC_BLUETOOTH_H_
#define INC_BLUETOOTH_H_

#include <stdint.h>

/*App BT Car Controller*/
/* ---------------- Ký tự lệnh ---------------- */
#ifndef BT_CH_FORWARD
#define BT_CH_FORWARD       'B'
#endif
#ifndef BT_CH_BACKWARD
#define BT_CH_BACKWARD      'F'
#endif
#ifndef BT_CH_LEFT
#define BT_CH_LEFT          'L'
#endif
#ifndef BT_CH_RIGHT
#define BT_CH_RIGHT         'R'
#endif
#ifndef BT_CH_FWD_LEFT
#define BT_CH_FWD_LEFT      'G'
#endif
#ifndef BT_CH_FWD_RIGHT
#define BT_CH_FWD_RIGHT     'H'
#endif
#ifndef BT_CH_BACK_LEFT
#define BT_CH_BACK_LEFT     'I'
#endif
#ifndef BT_CH_BACK_RIGHT
#define BT_CH_BACK_RIGHT    'J'
#endif
#ifndef BT_CH_STOP
#define BT_CH_STOP          'S'
#endif


#ifndef BT_CH_FORWARD_ALT
#define BT_CH_FORWARD_ALT   0
#endif
#ifndef BT_CH_BACKWARD_ALT
#define BT_CH_BACKWARD_ALT  0
#endif
#ifndef BT_CH_LEFT_ALT
#define BT_CH_LEFT_ALT      0
#endif
#ifndef BT_CH_RIGHT_ALT
#define BT_CH_RIGHT_ALT     0
#endif
#ifndef BT_CH_STOP_ALT
#define BT_CH_STOP_ALT      0
#endif


#ifndef BT_CASE_INSENSITIVE
#define BT_CASE_INSENSITIVE 1
#endif


#ifndef BT_MAX_SPEED_MPS
#define BT_MAX_SPEED_MPS        0.295f
#endif


#ifndef BT_MAX_TURN_PCT
#define BT_MAX_TURN_PCT         15.0f
#endif


#ifndef BT_TURN_SIGN
#define BT_TURN_SIGN            -1.0f
#endif


#ifndef BT_SPEED_RAMP_MPS2
#define BT_SPEED_RAMP_MPS2      0.2f
#endif
#ifndef BT_TURN_RAMP_PCTPS
#define BT_TURN_RAMP_PCTPS      90.0f
#endif


#ifndef BT_CMD_TIMEOUT_MS
#define BT_CMD_TIMEOUT_MS       0U
#endif


#ifndef BT_USE_SPEED_DIGITS
#define BT_USE_SPEED_DIGITS     0
#endif
#ifndef BT_DEFAULT_SPEED_SCALE
#define BT_DEFAULT_SPEED_SCALE  1.0f
#endif

/* ---------------- API ---------------- */
void     Bluetooth_Init(void);


uint8_t  Bluetooth_FeedByte(uint8_t ch);


void     Bluetooth_Update(float dt, uint8_t armed);

float    Bluetooth_GetSpeedSetpoint(void);
float    Bluetooth_GetTurnPct(void);

/* Debug */
uint8_t  Bluetooth_GetLastChar(void);
uint32_t Bluetooth_GetRxCount(void);
uint8_t  Bluetooth_IsCommandActive(void);

#endif /* INC_BLUETOOTH_H_ */

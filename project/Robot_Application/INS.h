#ifndef __INS__
#define __INS__

#include <main.h>

#define INS_CAL_SAMPLES    1000u   /* 上电静止标 Z 零偏的样本数，1 kHz 下 1 s */
#define INS_CAL_RATE_GATE  0.15f   /* |gz| 超过 0.15 rad/s 判为在动，丢弃该样本 */

typedef struct {
    float   Yaw_Total_Rad;   /* 连续偏航角 rad，过 ±π 不跳变 */
    float   Yaw_Total_Deg;   /* 同一角度，度 */
    float   Yaw_Rate_Rad;    /* 扣零偏后的 Z 角速度 rad/s */
    float   Gyro_Bias_Z;     /* Z 零偏 rad/s，标定完冻结 */
    uint8_t Cal_Done;        /* 1 = 零偏标定完成 */
    uint8_t Gyro_Online;     /* 在线标志，调用方按帧超时维护 */
} INS_Attitude_t;

extern INS_Attitude_t INS;

void    INS_Init(void);
uint8_t INS_Bias_Feed(float gz);        /* 静止时喂 Z 角速度；采满返回 1 */
void    INS_Update(float gz, float dt); /* 只做 yaw += (gz - bias) * dt */

#endif

#ifndef __IBUS_Driver_H
#define __IBUS_Driver_H

#include <main.h>

/*
 * FS-i6X / FlySky iBUS 接收解析（仅用于：底盘平动 + 3 档拨轮控制）
 *
 * iBUS 帧：115200 8N1，约 7ms 一帧，共 32 字节
 *   Byte[0..1]  : 帧头 0x20 0x40
 *   Byte[2..29] : 14 路通道，每路 uint16 小端（1000~2000，中位 1500）
 *   Byte[30..31]: 校验和 uint16 小端 = (0xFFFF - 前 30 字节之和) & 0xFFFF
 *
 * 接线：接收机 iBUS 口信号线 -> STM32 UART4_RX（usart.c 已配 115200 8N1），
 *       接收机与 STM32 共地；需要带 iBUS 口的接收机（FS-iA6B / FS-iA10B / X6B 等）。
 *
 * 接入点（USART_Driver.c，目前按用户要求暂不写）：
 *   1) USART_Init() 开头调用 IBUS_Init();
 *   2) HAL_UARTEx_RxEventCallback 的 huart4 分支调用
 *        IBUS_Data_Unpack(UART4_RX_Data, Size);
 */

/*---- iBUS 帧格式常量 ----*/
#define IBUS_FRAME_LEN       32
#define IBUS_HEAD_1          0x20
#define IBUS_HEAD_2          0x40
#define IBUS_CH_NUM          14
#define IBUS_CH_MID          1500      /* 通道中位（摇杆/开关回中） */
#define IBUS_CH_DEADZONE     60        /* 三段开关中位死区（通道值 ±60） */

/*---- FS-i6X 通道定义（出厂默认，Mode 2；数组下标 = 通道号 - 1）----*/
#define IBUS_CH_R_X          1         /* CH1 右摇杆 左右（副翼） */
#define IBUS_CH_R_Y          2         /* CH2 右摇杆 上下（升降） */
#define IBUS_CH_L_Y          3         /* CH3 左摇杆 上下（油门，Mode2 下不回中） */
#define IBUS_CH_L_X          4         /* CH4 左摇杆 左右（方向） */
#define IBUS_CH_VRA          5         /* CH5 左旋钮 VrA */
#define IBUS_CH_VRB          6         /* CH6 右旋钮 VrB */
#define IBUS_CH_SWA          7         /* CH7 两段开关 SWA（左肩） */
#define IBUS_CH_SWB          8         /* CH8 两段开关 SWB（左肩） */
#define IBUS_CH_SWC          5         /* CH9 三段开关 SWC（右肩） */
#define IBUS_CH_SWD          10        /* CH10 两段开关 SWD（右肩） */


#define IBUS_CH_VX         IBUS_CH_L_Y   /* 前后：左摇杆 上下（CH3） */
#define IBUS_CH_VY         IBUS_CH_L_X   /* 左右：左摇杆 左右（CH4） */


/*---- 3 档拨轮控制用哪一路：默认 SWC 三段开关（CH9）----*/
#define IBUS_CH_WHEEL        IBUS_CH_SWC

/*---- 方向校准（实测相反就改符号 / 取反）----*/
#define IBUS_VX_SIGN         (+1.0f)     
#define IBUS_VY_SIGN         (+1.0f)    
#define IBUS_WHEEL_SIGN      (-1.0f)


void IBUS_Init(void);
void IBUS_Data_Unpack(uint8_t *buf, uint16_t len);

#endif

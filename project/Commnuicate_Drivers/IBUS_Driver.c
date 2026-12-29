#include "IBUS_Driver.h"
#include "Remote_Control.h"


/* 通道值 1500±500 -> -1.0~+1.0 */
float IBUS_ChToFloat(uint16_t ch)
{
    float v = (ch - IBUS_CH_MID) / 500.0f;   /* 500 = 满偏幅值（通道值） */
    if (v >  1.0f) v =  1.0f;
    if (v < -1.0f) v = -1.0f;
    if (v > -0.04f && v < 0.04f) v = 0.0f;                 /* 摇杆中位小死区 ±0.04 */
    return v;
}

/* 三段开关（1000/1500/2000）-> -1 / 0 / +1 */
float IBUS_Wheel3Pos(uint16_t ch)
{
    float v;
    if      (ch > IBUS_CH_MID + IBUS_CH_DEADZONE) v =  1.0f;
    else if (ch < IBUS_CH_MID - IBUS_CH_DEADZONE) v = -1.0f;
    else                                          v =  0.0f;
    return v;
}

/* 把一帧已通过校验的 32B iBUS 数据写入 Remote */
void IBUS_ApplyFrame(const uint8_t *frame)
{
    uint16_t ch[IBUS_CH_NUM];
    uint8_t i;

    for (i = 0; i < IBUS_CH_NUM; i++)                      /* 帧头后 14 路小端 uint16 */
        ch[i] = (uint16_t)frame[2 + 2 * i] | ((uint16_t)frame[2 + 2 * i + 1] << 8); /* 拼接高八位和低八位 */

    /* 平动：下游 RemoteControl_Float() 用 Left_X 算 Vx、用 Left_Y 算 Vy */
    Remote.Left_X = IBUS_VX_SIGN * IBUS_ChToFloat(ch[IBUS_CH_VX - 1]);
    Remote.Left_Y = IBUS_VY_SIGN * IBUS_ChToFloat(ch[IBUS_CH_VY - 1]);
    /* 3 档拨轮：下游 RemoteControl_Bool() 按 >0.7 / <-0.7 / 中间 切换 失能 / 小陀螺 / 平动 */
    Remote.Wheel  = IBUS_WHEEL_SIGN * IBUS_Wheel3Pos(ch[IBUS_CH_WHEEL - 1]);

    /* 云台暂不接：右摇杆量清零，防止 Yaw / Pitch 目标被改 */
    Remote.Right_X = IBUS_VX_SIGN * IBUS_ChToFloat(ch[IBUS_CH_R_X-1]);
    Remote.Right_Y = 0.0f;

    /* 注意：此处不要写 Remote.Mode ——
     * 它由 RemoteControl_Bool() 维护（拨轮上拨写 C、回中写 N），每帧覆盖会顶掉失能状态 */

    Remote.If_Remote_Connect     = 1;
    Remote.Remote_GetData_Ticker = 0;                      /* 喂狗：清断连计时 */
    Remote.If_Remote_Data_New    = 1;                      /* 每帧置 1，Robo_Task 消费后清 0 */
}

/* 串口一包数据 */
void IBUS_Data_Unpack(uint8_t *buf, uint16_t len)
{
    uint16_t i;

    if (buf == NULL || len < IBUS_FRAME_LEN) return;       /* 空指针和长度不都的舍弃 */

    for (i = 0; i + IBUS_FRAME_LEN <= len; i++)            /* 在缓冲区中找 0x20 0x40 */
    {
        if (buf[i] == IBUS_HEAD_1 && buf[i + 1] == IBUS_HEAD_2)
        {
            uint16_t sum = 0xFFFF;                         /* 校验 = 0xFFFF - 前 30 字节和 */
            uint16_t crc_rx;                               /*  帧尾两字节读回来拼成的校验和 */
            uint8_t  k;
            for (k = 0; k < 30; k++) sum = (uint16_t)(sum - buf[i + k]); /* 逐字节扣除 */
            crc_rx = (uint16_t)buf[i + 30] | ((uint16_t)buf[i + 31] << 8);
            if (sum == crc_rx)                             /* 检验两者是否一致 */
            {
                IBUS_ApplyFrame(&buf[i]);                  /* 解析 14 路通道写进 Remote.*（Vx/Vy/拨轮等）*/
                i = (uint16_t)(i + IBUS_FRAME_LEN - 1);    /* 跳过整帧，后面还有帧继续扫 */
            }
        }
    }
}

/* 上电初始化 */
void IBUS_Init(void)
{
    Remote.Mode                  = Remote_Mode_C;
    Remote.If_Remote_Connect     = 0;
    Remote.If_Remote_Data_New    = 0;
    Remote.Remote_GetData_Ticker = 0;
}

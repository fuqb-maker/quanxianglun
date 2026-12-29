//用于计算时间差
//用两个时间戳，注意理解
#include "DWT.h"

DWT_Time_t SysTime;
//换算常数(只读)(总频率为170MHz情况下)
static uint32_t CPU_FREQ_Hz, CPU_FREQ_Hz_ms, CPU_FREQ_Hz_us;//170,000,000 170,000 170(每us有170计数，前面类推)
//私有记忆(每次调用改写)
static uint32_t CYCCNT_RoundCount;//记过几次2^32

static uint32_t CYCCNT_LAST;//上一次读数，给计圈用（上一次读到的 CYCCNT 值，只服务于记圈判断）

uint64_t CYCCNT64;//把圈数和当前读数拼起来的 64 位总计数

static void DWT_CNT_Update(void);//给 32 位计数器“记圈数”

//
void DWT_Init(uint32_t CPU_Freq_mHz)
{
    /* 使能DWT外设 */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

    /* DWT CYCCNT寄存器计数清0 */
    DWT->CYCCNT = (uint32_t)0u;

    /* 使能Cortex-M DWT CYCCNT寄存器 */
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    CPU_FREQ_Hz = CPU_Freq_mHz * 1000000;
    CPU_FREQ_Hz_ms = CPU_FREQ_Hz / 1000;
    CPU_FREQ_Hz_us = CPU_FREQ_Hz / 1000000;
    CYCCNT_RoundCount = 0;
}

//
float DWT_GetDeltaT(uint32_t *cnt_last)
{
    volatile uint32_t cnt_now = DWT->CYCCNT;
    float dt = ((uint32_t)(cnt_now - *cnt_last)) / ((float)(CPU_FREQ_Hz));//得计数差再除主频
    *cnt_last = cnt_now;

    DWT_CNT_Update();

    return dt;
}

//
double DWT_GetDeltaT64(uint32_t *cnt_last)
{
    volatile uint32_t cnt_now = DWT->CYCCNT;
    double dt = ((uint32_t)(cnt_now - *cnt_last)) / ((double)(CPU_FREQ_Hz));
    *cnt_last = cnt_now;

    DWT_CNT_Update();

    return dt;
}

//
void DWT_SysTimeUpdate(void)
{
    volatile uint32_t cnt_now = DWT->CYCCNT;
    static uint64_t CNT_TEMP1, CNT_TEMP2, CNT_TEMP3;

    DWT_CNT_Update();

    CYCCNT64 = (uint64_t)CYCCNT_RoundCount * (uint64_t)UINT32_MAX + (uint64_t)cnt_now;//拼成64位总计数(max可以加个1)
    CNT_TEMP1 = CYCCNT64 / CPU_FREQ_Hz;                                               //总秒数（整数部分）
    CNT_TEMP2 = CYCCNT64 - CNT_TEMP1 * CPU_FREQ_Hz;                                   //余下的计数
    SysTime.s = CNT_TEMP1;                         
    SysTime.ms = CNT_TEMP2 / CPU_FREQ_Hz_ms;                                          //再余->毫秒
    CNT_TEMP3 = CNT_TEMP2 - SysTime.ms * CPU_FREQ_Hz_ms;
    SysTime.us = CNT_TEMP3 / CPU_FREQ_Hz_us;                                          //再余->微秒    
} 

//计数拆成秒
float DWT_GetTimeline_s(void)
{
    DWT_SysTimeUpdate();

    float DWT_Timelinef32 = SysTime.s + SysTime.ms * 0.001f + SysTime.us * 0.000001f;

    return DWT_Timelinef32;
}

//计数拆成毫秒
float DWT_GetTimeline_ms(void)
{
    DWT_SysTimeUpdate();

    float DWT_Timelinef32 = SysTime.s * 1000 + SysTime.ms + SysTime.us * 0.001f;

    return DWT_Timelinef32;
}

//计数拆成微秒
uint64_t DWT_GetTimeline_us(void)
{
    DWT_SysTimeUpdate();

    uint64_t DWT_Timelinef32 = SysTime.s * 1000000 + SysTime.ms * 1000 + SysTime.us;

    return DWT_Timelinef32;
}

//
static void DWT_CNT_Update(void)
{
    volatile uint32_t cnt_now = DWT->CYCCNT;

    if (cnt_now < CYCCNT_LAST)//当前计数比上次下，说明翻圈了
        CYCCNT_RoundCount++;

    CYCCNT_LAST = cnt_now;
}

//延时(wait是秒)
void DWT_Delay(float Delay)
{
    uint32_t tickstart = DWT->CYCCNT;
    float wait = Delay;

    while ((DWT->CYCCNT - tickstart) < wait * (float)CPU_FREQ_Hz)
    {
    }
}

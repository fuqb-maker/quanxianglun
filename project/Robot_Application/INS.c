#include "INS.h"
#include <math.h>
#include <string.h>

#define INS_RAD2DEG  57.295779513f   /* 1 rad = 180/π 度；乘它即可 rad→deg */
INS_Attitude_t INS;                  /* 全局姿态状态实例 */

static float s_bias_sum;             /* 零偏累加和 */
static uint16_t s_bias_cnt;          /* 参与平均的有效样本计数 */

void INS_Init(void)                  /* 上电清零 */
{ 
  memset(&INS, 0, sizeof INS);
  s_bias_sum = 0.0f; 
  s_bias_cnt = 0u; 
}

//每次读到一个读数，就把它交给标定函数 INS_Bias_Feed(gz)，让它累加起来求平均，得到零偏
uint8_t INS_Bias_Feed(float gz)       /* 标定喂数：车静止时每拍调一次，返回 1 表示标定完成 */
{
    if (INS.Cal_Done) { return 1u; }                  /* 已标完：直接返回 1 */
    if (fabsf(gz) > INS_CAL_RATE_GATE) { return 0u; } /* 在动：丢弃该样本 */
    s_bias_sum += gz; s_bias_cnt++;                   /* 累加、计数 */
    INS.Gyro_Bias_Z = s_bias_sum / (float)s_bias_cnt; /* 实时均值 = 零偏估计 */
    if (s_bias_cnt >= INS_CAL_SAMPLES) { INS.Cal_Done = 1u; } /* 采满 1000 个冻结 */
    return INS.Cal_Done;
}

void INS_Update(float gz, float dt)   /* 姿态解算主函数 */
{
    float yaw;
    if (dt <= 0.0f || dt > 0.05f) { return; }         /* 首拍 Dt 异常（上电至今）跳过 */
    yaw = INS.Yaw_Total_Rad + (gz - INS.Gyro_Bias_Z) * dt; /* 角度 += 角速度 × 时间 */
    INS.Yaw_Total_Rad = yaw;                          /* 写回连续偏航角 */
    INS.Yaw_Total_Deg = yaw * INS_RAD2DEG;            /* 同时给一份度数 */
    INS.Yaw_Rate_Rad  = gz - INS.Gyro_Bias_Z;         /* 扣零偏后的 Z 角速度 */
}


/* ---- 4 个总线回调：BMI088 驱动只通过这 4 个函数指针碰硬件，不直接碰 HAL ---- */
static void ins_cs_acc(uint8_t lv)        // 加速度计片选回调（PE3）：lv=0 拉低选中，lv=1 拉高释放
{
    HAL_GPIO_WritePin(IMU_ACC_GPIO_Port, IMU_ACC_Pin, lv ? GPIO_PIN_SET : GPIO_PIN_RESET);      // 写 PE3：三目运算把 0/1 变成低/高
}

static void ins_cs_gyro(uint8_t lv)       // 陀螺仪片选回调（PE4）：约定同上
{
    HAL_GPIO_WritePin(IMU_GYRO_GPIO_Port, IMU_GYRO_Pin, lv ? GPIO_PIN_SET : GPIO_PIN_RESET);     // 写 PE4；两路片选分开才能单独读某颗芯片
}

static uint8_t ins_xfer(uint8_t tx)       // SPI 单字节全双工交换：发 1 字节同时收 1 字节
{
    uint8_t rx = 0u;                      // 接收变量先清 0，防超时时返回未初始化的值
    HAL_SPI_TransmitReceive(&hspi4, &tx, &rx, 1u, 1u);   // SPI4（Mode3、5.31MHz）收发各 1 字节，超时 1ms（实际约 1.5µs）
    return rx;                            // 返回 MISO 收回来的字节（读操作时就是寄存器值）
}

static void ins_delay_ms(uint32_t ms)     // 毫秒延时回调：只在 BMI088_Init 的复位/上电时序里被调用
{
    osDelay(ms);                          // 任务里必须用 osDelay（让出 CPU），不能死等的 HAL_Delay
}

static const BMI088_Bus_t s_ins_bus = { ins_cs_acc, ins_cs_gyro, ins_xfer, ins_delay_ms };  // 按驱动固定顺序打包成“总线束”

/* ---- 任务主体：约 1kHz 读陀螺 → 前 1s 静止标零偏 → 之后积分出 yaw ---- */
void INS_Task(void const *argument)        // 任务本体，死循环不返回；argument 是 CMSIS 固定参数，这里不用
{
    uint32_t t_last = DWT->CYCCNT;        // 当前周期计数值作“上次时间戳”（170MHz：1ms=170000 个数）
    uint8_t  fail = 0u;                   // 连续读失败计数，初始 0，用于判掉线
    BMI088_Raw_t raw;                     // 一帧原始数据容器：加速度/陀螺各 3 轴 int16 + 温度

    osDelay(50);                          // 先等 50ms，让 BMI088 上电稳定
    while (BMI088_Init(&s_ins_bus) != BMI088_OK) { osDelay(100); }   // 初始化（切SPI/查ID/配量程/回读校验），失败每 100ms 重试
    INS_Init();                           // 清空姿态状态：yaw=0、零偏累加=0、Cal_Done=0、Gyro_Online=0

    for (;;)                              // 无限循环；末尾 osDelay(1) → 频率≈1kHz
    {
        float dt = DWT_GetDeltaT(&t_last);            // 距上次真实时间(秒)=周期差/170e6，并更新 t_last

        if (BMI088_ReadRaw(&raw) == BMI088_OK)        // 读一帧（加速度6B+陀螺8B+温度2B）；成功才处理
        {
            float gz = - (float)raw.gyro_z * BMI088_GYRO_LSB_TO_RADS;   // 原始计数×1.065e-3=rad/s（±2000°/s 量程）
            fail = 0u;                                // 读成功 → 失败计数清零
            INS.Gyro_Online = 1u;                     // 置在线标志（云台出力、小陀螺门控都看它）
            if (!INS.Cal_Done) { INS_Bias_Feed(gz); } // 标定阶段：喂平均器（|gz|>0.15rad/s 丢弃），满 1000 拍≈1s 冻结零偏
            else               { INS_Update(gz, dt); }// 标定完：yaw += (gz−零偏)×dt，同时更新 Yaw_Total_Deg / Yaw_Rate_Rad
        }
        else if (++fail >= 20u)                       // 读失败：自增；“连续”20 次（≈20ms）才判掉线
        {
            INS.Gyro_Online = 0u;                     // 清在线标志：下游停用 yaw；恢复后从旧角度继续（掉线期间角度不补）
        }
        osDelay(1);                                   // 睡 1 tick（tick=1000Hz→1ms），形成 1kHz 节拍
    }
}

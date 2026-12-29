#ifndef __BMI088_H                  /* 防重包含守卫：若 __BMI088_H 尚未定义，就继续展开本文件；重复包含时会整段跳过 */
#define __BMI088_H                  /* 立刻定义本标记，使同一编译单元内后续再包含时 #ifndef 为假 */

#include <stdint.h>                 /* 只用标准整数类型（uint8_t / int16_t 等），因此本驱动不依赖 HAL_xxx.h 也能编译 */

/*===========================================================================
 * BMI088 六轴 IMU 驱动（清洁重写版）
 * 依据：Bosch BMI088 Data Sheet BST-BMI088-DS001（Rev 1.4/1.9 通用寄存器表）
 *
 * 硬件接口：SPI（参考工程用 SPI4：CPOL=1, CPHA=2EDGE 即 Mode 3, 5.3125 MHz）
 *   - 加速度计与陀螺仪是两个独立 SPI 从机，各有自己的 CS（低有效）
 *   - 加速度计上电默认处于 I2C 模式，必须先给一次 CSB1 上升沿（做一次伪读）
 *     才切到 SPI 模式（手册 §6.1 初始化说明）
 *   - 读操作：陀螺仪 "地址字节(bit7=1) + 数据..."；加速度计在地址字节之后
 *     多一个"哑元字节(dummy byte)"，数据从第 3 个字节开始（手册 §6.1.2）
 *
 * 量程与换算（本文件默认配置，可改宏后换算系数自动跟着变）：
 *   加速度计 ±6 g : 5460 LSB/g        -> 1 LSB = 9.80665 / 5460 = 1.7961e-3 m/s^2
 *   陀螺仪  ±2000 dps : 16.384 LSB/(°/s) -> 1 LSB = (pi/180)/16.384 = 1.06526e-3 rad/s
 *   温度   11 bit 有符号：T(°C) = raw * 0.125 + 23（手册 §5.3.8，寄存器 0x22/0x23）
 *=========================================================================*/

/* ---------------- 选型配置：改这里其中一个值，下面 #if 链会自动选中对应换算系数 ---------------- */
#define BMI088_ACC_RANGE_6G        1u    /* 加速度计量程：0=±3g 1=±6g 2=±12g 3=±24g；当前 1u 即 ±6g */
#define BMI088_ACC_ODR_800HZ       0x0Bu /* 加速度计输出数据率：0x05=12.5Hz … 0x09=200Hz 0x0A=400Hz 0x0B=800Hz 0x0C=1600Hz */
#define BMI088_ACC_BWP_NORMAL      0x0Au /* 加速度计滤波带宽 acc_bwp：0x08=OSR4 0x09=OSR2 0x0A=Normal（手册推荐 Normal） */
#define BMI088_ACC_CONF_VAL        ((BMI088_ACC_BWP_NORMAL << 4) | BMI088_ACC_ODR_800HZ) /* 拼成写入 0x40 的整字节：高4位=bwp、低4位=odr，结果 0xAB */

#define BMI088_GYRO_RANGE_2000DPS  0x00u /* 陀螺仪量程：0x00=±2000 0x01=±1000 0x02=±500 0x03=±250 0x04=±125 °/s；当前 ±2000 */
#define BMI088_GYRO_BW_2000_230HZ  0x01u /* 陀螺仪带宽（写 0x10 的低 3 位）：0x01=2000Hz 输出 / 230Hz 滤波；0x00=2000/532 */

#if (BMI088_ACC_RANGE_6G == 0u)          /* 编译期判断：量程选的是 ±3g 吗？ */
  #define BMI088_ACC_LSB_PER_G      10920.0f /* 是：±3g 量程灵敏度 10920 LSB 对应 1 g（手册加速度灵敏度表） */
#elif (BMI088_ACC_RANGE_6G == 1u)        /* 否则看是不是 ±6g */
  #define BMI088_ACC_LSB_PER_G      5460.0f  /* 是：±6g 量程灵敏度 5460 LSB/g */
#elif (BMI088_ACC_RANGE_6G == 2u)        /* 否则看是不是 ±12g */
  #define BMI088_ACC_LSB_PER_G      2730.0f  /* 是：±12g 量程灵敏度 2730 LSB/g */
#else                                    /* 剩下的情况按 ±24g 处理 */
  #define BMI088_ACC_LSB_PER_G      1365.0f  /* ±24g 量程灵敏度 1365 LSB/g */
#endif                                   /* 加速度灵敏度 #if 链结束 */

#if (BMI088_GYRO_RANGE_2000DPS == 0x00u) /* 编译期判断：陀螺量程选的是 ±2000°/s 吗？ */
  #define BMI088_GYRO_LSB_PER_DPS   16.384f  /* 是：每 (°/s) 对应 16.384 个计数 */
#elif (BMI088_GYRO_RANGE_2000DPS == 0x01u) /* 否则看是不是 ±1000°/s */
  #define BMI088_GYRO_LSB_PER_DPS   32.768f  /* ±1000°/s：每 (°/s) 计数翻倍 = 32.768 */
#elif (BMI088_GYRO_RANGE_2000DPS == 0x02u) /* 否则看是不是 ±500°/s */
  #define BMI088_GYRO_LSB_PER_DPS   65.536f  /* ±500°/s：65.536 LSB/(°/s) */
#elif (BMI088_GYRO_RANGE_2000DPS == 0x03u) /* 否则看是不是 ±250°/s */
  #define BMI088_GYRO_LSB_PER_DPS   131.072f /* ±250°/s：131.072 LSB/(°/s) */
#else                                    /* 剩下的情况按 ±125°/s 处理 */
  #define BMI088_GYRO_LSB_PER_DPS   262.144f /* ±125°/s：262.144 LSB/(°/s) */
#endif                                   /* 陀螺灵敏度 #if 链结束 */

#define BMI088_ACC_LSB_TO_MPS2     (9.80665f / BMI088_ACC_LSB_PER_G)    /* 加速度换算：每计数多少 m/s²。量纲 m/s² per LSB；±6g 时 = 9.80665/5460 ≈ 1.7961e-3 */
#define BMI088_GYRO_LSB_TO_RADS    ((3.14159265358979f / 180.0f) / BMI088_GYRO_LSB_PER_DPS) /* 角速度换算：每计数多少 rad/s。先把 1° 换成 π/180 rad，再除每 (°/s) 的计数；±2000 时 ≈ 1.06526e-3 */
#define BMI088_TEMP_LSB_TO_CENTI   0.125f   /* 温度分辨率：每个计数 0.125 °C（手册 §5.3.8，11 bit 有符号） */
#define BMI088_TEMP_OFFSET_C       23.0f    /* 温度零点偏移：原始 0 对应 23 °C（手册） */

/* ---------------- 错误位（多个错误按位或在一起返回，便于一次定位多个坏点） ---------------- */
#define BMI088_OK                  0x00u    /* 无错误 */
#define BMI088_ERR_BUS             0x01u    /* 总线回调未提供：Init/Read 时 bus 指针为空或四个回调有空 */
#define BMI088_ERR_ACC_ID          0x02u    /* 加速度计 WhoAmI 不是 0x1E：没接上 / 没切进 SPI 模式 / 读到 0x00 或 0xFF */
#define BMI088_ERR_GYRO_ID         0x04u    /* 陀螺仪 WhoAmI 不是 0x0F：同上 */
#define BMI088_ERR_ACC_CFG         0x08u    /* 加速度计配置回读不一致：0x40/0x41 写进去的值读回来对不上 */
#define BMI088_ERR_GYRO_CFG        0x10u    /* 陀螺仪配置回读不一致：0x0F/0x10/0x11 写进去的值读回来对不上 */
#define BMI088_ERR_GYRO_FRAME      0x20u    /* 读陀螺 8 字节突发时，首字节（芯片 ID）不是 0x0F：帧错位或总线干扰 */

/* ---------------- 平台接口（由使用方填 SPI + GPIO，驱动内不出现任何 HAL 调用） ----------------
 * acc_cs(level)  : level=0 拉低选中加速度计(CSB1)，level=1 拉高释放
 * gyro_cs(level) : 同上，对应陀螺仪 CSB2
 * xfer(tx)       : 全双工交换 1 字节：发出 tx 的同时把 MISO 上的字节收回来作返回值
 * delay_ms(ms)   : 毫秒延时
 * 说明：初始化中用阻塞延时即可（总耗时 < 60 ms）；运行期读取不需延时。
 */
typedef struct                          /* "总线束"结构体：把 4 个硬件动作打包传给驱动 */
{
    void    (*acc_cs)(uint8_t level);   /* 函数指针①：拉/放加速度计片选（参数 0=选中，1=释放） */
    void    (*gyro_cs)(uint8_t level);  /* 函数指针②：拉/放陀螺仪片选（参数 0=选中，1=释放） */
    uint8_t (*xfer)(uint8_t tx);        /* 函数指针③：SPI 交换 1 字节，返回收到的字节 */
    void    (*delay_ms)(uint32_t ms);   /* 函数指针④：延时毫秒 */
} BMI088_Bus_t;                         /* 类型名 BMI088_Bus_t：驱动只有通过它才知道总线怎么操作 */

typedef struct                          /* 原始计数结构体：不做任何物理换算的 int16 计数 */
{
    int16_t acc_x, acc_y, acc_z;        /* 加速度三轴原始计数（LSB，±32768 量级） */
    int16_t gyro_x, gyro_y, gyro_z;     /* 角速度三轴原始计数（LSB） */
    int16_t temp_raw;                   /* 温度原始值：11 bit 有符号数（-1024…1023） */
} BMI088_Raw_t;                         /* 类型名 BMI088_Raw_t */

typedef struct                          /* 物理量结构体：已换算成 m/s²、rad/s、°C */
{
    float acc_x, acc_y, acc_z;          /* 加速度 m/s²：静止平放且 Z 轴朝上时约 (0, 0, +9.81) */
    float gyro_x, gyro_y, gyro_z;       /* 角速度 rad/s（未扣零偏；零偏由 INS 层负责） */
    float temp_c;                       /* 芯片温度 °C */
} BMI088_Data_t;                        /* 类型名 BMI088_Data_t */

/* 返回值约定：BMI088_OK(0) 成功；否则返回 BMI088_ERR_* 位或组合。
 * 注意：若加速度计或陀螺仪不在 SPI 模式/接线错误，读出的 ID 会是 0x00 或 0xFF。 */
uint8_t BMI088_Init(const BMI088_Bus_t *bus);   /* 初始化：传总线束指针，返回错误位掩码（会做软复位、写配置并回读校验） */
uint8_t BMI088_ReadRaw(BMI088_Raw_t *raw);      /* 只读原始计数：不乘系数，适合自己想做滤波/调试时用 */
uint8_t BMI088_Read(BMI088_Data_t *out);        /* 读并换算成物理量：内部先调 ReadRaw，再乘换算系数 */
void    BMI088_WhoAmI(uint8_t *acc_id, uint8_t *gyro_id); /* 只读两颗芯片的 ID：查接线/模式用，正常应得 0x1E 与 0x0F */

#endif /* __BMI088_H */                 /* 守卫结束 */

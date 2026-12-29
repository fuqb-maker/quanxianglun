#include "BMI088.h"                     /* 引入本驱动的类型、换算宏与错误位定义 */

/*===========================================================================
 * 寄存器地址（Bosch BMI088 Data Sheet 第 5 章）
 * 括号内为数据手册章节号，便于对照核对
 *=========================================================================*/
#define REG_ACC_CHIP_ID        0x00u /* 加速度计 WhoAmI 寄存器（§5.3.1）；读出来应是 0x1E */
#define REG_ACC_ERR_REG        0x02u /* 加速度计错误寄存器（§5.3.3） */
#define REG_ACC_STATUS         0x03u /* 加速度计状态寄存器：bit7 = drdy（数据就绪） */
#define REG_ACC_XOUT_L         0x12u /* 加速度 X/Y/Z 起始地址：0x12~0x17 共 6 字节，小端 int16 */
#define REG_ACC_TEMP_MSB       0x22u /* 温度起始地址：0x22/0x23 共 2 字节，11 bit 高 3 位对齐在 MSB */
#define REG_ACC_CONF           0x40u /* 加速度计配置寄存器：bit[7:4]=acc_bwp，bit[3:0]=acc_odr */
#define REG_ACC_RANGE          0x41u /* 加速度计量程寄存器：bit[1:0]=acc_range */
#define REG_ACC_PWR_CONF       0x7Cu /* 加速度计电源配置：0x00=正常(active)，0x03=挂起(suspend) */
#define REG_ACC_PWR_CTRL       0x7Du /* 加速度计电源控制：0x04=打开(enable)，0x00=关闭 */
#define REG_ACC_SOFTRESET      0x7Eu /* 加速度计软复位：写 0xB6，手册说 1 ms 后配置回默认值 */

#define REG_GYRO_CHIP_ID       0x00u /* 陀螺仪 WhoAmI 寄存器（§5.5.1）；读出来应是 0x0F */
#define REG_GYRO_X_L           0x02u /* 陀螺仪 X/Y/Z 起始地址：0x02~0x07 共 6 字节，小端 int16 */
#define REG_GYRO_RANGE         0x0Fu /* 陀螺仪量程寄存器 */
#define REG_GYRO_BANDWIDTH     0x10u /* 陀螺仪带宽寄存器：bit7 只读恒为 1，bit[2:0] 选 ODR/滤波器带宽 */
#define REG_GYRO_LPM1          0x11u /* 陀螺仪电源模式：0x00=正常，0x80=挂起，0x20=深度挂起 */
#define REG_GYRO_SOFTRESET     0x14u /* 陀螺仪软复位：写 0xB6，手册说 30 ms 后配置回默认值 */
#define REG_GYRO_INT_CTRL      0x15u /* 陀螺仪中断控制：0x80 使能 new-data 中断功能 */

#define ACC_CHIP_ID_VALUE      0x1Eu /* 加速度计芯片 ID 的正确值（手册固定 0x1E） */
#define GYRO_CHIP_ID_VALUE     0x0Fu /* 陀螺仪芯片 ID 的正确值（手册固定 0x0F） */
#define SW_RESET_VALUE         0xB6u /* 写进 0x7E / 0x14 的软复位魔数（手册规定，不是随便的数） */

/* 时序余量：手册标称值写在右侧注释，实际取值略留余量防边界 */
#define ACC_RESET_DELAY_MS     5u    /* 加速度计软复位后等 5 ms（手册：1 ms） */
#define ACC_POWERUP_DELAY_MS   5u    /* 写 ACC_PWR_CTRL=0x04 后等 5 ms（手册：≥5 ms） */
#define ACC_ACTIVE_DELAY_MS    1u    /* 写 ACC_PWR_CONF=0x00 后等 1 ms（手册：≥1 ms） */
#define GYRO_RESET_DELAY_MS    35u   /* 陀螺仪软复位后等 35 ms（手册：30 ms） */

static const BMI088_Bus_t *s_bus = 0;  /* 保存调用方传入的总线束指针（文件内全局）；0 表示尚未初始化 */

/*===========================================================================
 * 底层 SPI 收发：这几行是"怎样把字节送到芯片"，不含任何寄存器知识
 * 加速度计读：CS↓ -> 地址(bit7=1) -> 哑元 -> 数据... -> CS↑  （手册 §6.1.2）
 * 陀螺仪读  ：CS↓ -> 地址(bit7=1) -> 数据...          -> CS↑  （手册 §6.1.1）
 * 写操作两者相同：CS↓ -> 地址(bit7=0) -> 数据 -> CS↑
 *=========================================================================*/
static uint8_t acc_read_reg(uint8_t reg)   /* 加速度计"读 1 个寄存器"：输入寄存器地址，输出读到的 1 字节 */
{
    uint8_t v;                             /* 用来暂存读回来的字节 */
    s_bus->acc_cs(0u);                     /* 片选拉低（0 = 选中加速度计），开始一次 SPI 事务 */
    s_bus->xfer((uint8_t)(reg | 0x80u));   /* 发地址字节：bit7 置 1 表示"读"，低 7 位是寄存器地址 */
    s_bus->xfer(0xFFu);                    /* 加速度计多一个哑元字节：发任意值（0xFF 为占位）只为产生时钟，返回值丢弃 */
    v = s_bus->xfer(0xFFu);                /* 第三拍才是真正数据：发占位字节换回 MISO 上的答案 */
    s_bus->acc_cs(1u);                     /* 片选拉高（1 = 释放），一次事务必须以 CS 上升沿结束 */
    return v;                              /* 返回读到的寄存器值 */
}

static void acc_read_burst(uint8_t reg, uint8_t *buf, uint8_t len) /* 加速度计"连续读 len 个寄存器"到 buf */
{
    s_bus->acc_cs(0u);                     /* 选中加速度计 */
    s_bus->xfer((uint8_t)(reg | 0x80u));   /* 发起始地址（bit7=1 读） */
    s_bus->xfer(0xFFu);                    /* 丢掉哑元字节（这一拍是加速度计强制的空转时钟） */
    while (len-- > 0u) { *buf++ = s_bus->xfer(0xFFu); } /* 循环 len 次：每拍发 0xFF 换回 1 字节，写进 buf 并后移指针 */
    s_bus->acc_cs(1u);                     /* 释放片选，突发读结束 */
}
/* 注：参考工程把"哑元"写成再发一次 reg|0x80（宏里先发一次、read_muli_reg 再发一次），
 *     效果等价但容易误读；这里显式写哑元字节，意图清晰。 */

static void acc_write_reg(uint8_t reg, uint8_t val) /* 加速度计"写 1 个寄存器"：地址 + 数值 */
{
    s_bus->acc_cs(0u);                     /* 选中加速度计 */
    s_bus->xfer((uint8_t)(reg & 0x7Fu));   /* 发地址字节并清 bit7（bit7=0 表示"写"） */
    s_bus->xfer(val);                      /* 紧接着发要写入的数据 */
    s_bus->acc_cs(1u);                     /* 释放片选，写入完成 */
}

static uint8_t gyro_read_reg(uint8_t reg)  /* 陀螺仪"读 1 个寄存器"：与加速度计相比没有哑元字节 */
{
    uint8_t v;                             /* 暂存读回来的字节 */
    s_bus->gyro_cs(0u);                    /* 选中陀螺仪 */
    s_bus->xfer((uint8_t)(reg | 0x80u));   /* 发地址（bit7=1 读） */
    v = s_bus->xfer(0xFFu);                /* 下一拍直接就是数据，不需要哑元 */
    s_bus->gyro_cs(1u);                    /* 释放片选 */
    return v;                              /* 返回读到的值 */
}

static void gyro_read_burst(uint8_t reg, uint8_t *buf, uint8_t len) /* 陀螺仪连续读 len 字节到 buf（无哑元） */
{
    s_bus->gyro_cs(0u);                    /* 选中陀螺仪 */
    s_bus->xfer((uint8_t)(reg | 0x80u));   /* 发起始地址（bit7=1 读） */
    while (len-- > 0u) { *buf++ = s_bus->xfer(0xFFu); } /* 逐字节收：发 0xFF 换 1 字节，写 buf 后指针++ */
    s_bus->gyro_cs(1u);                    /* 释放片选 */
}

static void gyro_write_reg(uint8_t reg, uint8_t val) /* 陀螺仪"写 1 个寄存器"：地址 + 数值 */
{
    s_bus->gyro_cs(0u);                    /* 选中陀螺仪 */
    s_bus->xfer((uint8_t)(reg & 0x7Fu));   /* 发地址（清 bit7 = 写） */
    s_bus->xfer(val);                      /* 发要写入的数据 */
    s_bus->gyro_cs(1u);                    /* 释放片选 */
}

static uint8_t s_delay_ok(void)            /* 自检：总线束指针及其 4 个回调是否都有效（非空） */
{
    return (uint8_t)(s_bus != 0 && s_bus->acc_cs && s_bus->gyro_cs /* 指针非空，且两路片选回调都存在 */
                     && s_bus->xfer && s_bus->delay_ms);             /* 且收发回调与延时回调也都存在；结果强转成 0/1 */
}

/*===========================================================================
 * 初始化：按手册的时序逐颗配置，再把配置读回来比对
 *=========================================================================*/
uint8_t BMI088_Init(const BMI088_Bus_t *bus) /* 入口：传入总线束；返回错误位（0 = 全成功） */
{
    uint8_t err = BMI088_OK;               /* 错误累加器：多个问题用 |= 叠在一起，最后一次性返回 */
    uint8_t id;                            /* 存读回来的芯片 ID，便于查因 */

    s_bus = bus;                           /* 记下总线束，后面的所有 SPI 操作都通过它进行 */
    if (!s_delay_ok()) { return BMI088_ERR_BUS; } /* 回调不齐全就立即返回总线错误，避免空指针调用崩溃 */

    /*--- 1. 加速度计：首次 CS 上升沿把它从默认的 I2C 模式切到 SPI 模式 ---*/
    (void)acc_read_reg(REG_ACC_CHIP_ID);     /* 伪读：这次返回值无意义，只为在 CSB1 上制造一次 "拉低→拉高" 的上升沿 */
    s_bus->delay_ms(1u);                     /* 等 1 ms 让芯片完成接口切换并稳定 */
    id = acc_read_reg(REG_ACC_CHIP_ID);      /* 现在才是真读 WhoAmI，看是否为 0x1E */
    if (id != ACC_CHIP_ID_VALUE)             /* 如果没读对：可能是寄存器还乱，先软复位再试一次 */
    {
        /* 复位后再给一次机会：有的板子第一次上电寄存器状态不稳定 */
        acc_write_reg(REG_ACC_SOFTRESET, SW_RESET_VALUE); /* 写 0xB6 让加速度计全部寄存器回默认 */
        s_bus->delay_ms(ACC_RESET_DELAY_MS); /* 等 5 ms（手册只要求 1 ms，此处留余量） */
        id = acc_read_reg(REG_ACC_CHIP_ID);  /* 复位后重新读一次 WhoAmI */
    }
    if (id != ACC_CHIP_ID_VALUE) { err |= BMI088_ERR_ACC_ID; } /* 两次都不对，记下"加速度计 ID 错"并继续走完其余步骤 */

    /* 加速度计软复位并等待（手册：1 ms 内恢复默认配置） */
    acc_write_reg(REG_ACC_SOFTRESET, SW_RESET_VALUE); /* 无论前面是否复位过，这里统一再复位一次，确保配置从干净状态开始 */
    s_bus->delay_ms(ACC_RESET_DELAY_MS);     /* 等复位完成 */

    /* 上电顺序（手册第 3 章建议）：
     *   先 ACC_PWR_CTRL=0x04 使能加速度计 -> 等 >=5 ms
     *   再 ACC_PWR_CONF=0x00 进入 active -> 等 >=1 ms */
    acc_write_reg(REG_ACC_PWR_CTRL, 0x04u);  /* 第一步：打开加速度计电源（0x04 = acc_enable） */
    s_bus->delay_ms(ACC_POWERUP_DELAY_MS);   /* 等 5 ms（手册要求 ≥5 ms） */
    acc_write_reg(REG_ACC_PWR_CONF, 0x00u);  /* 第二步：从挂起切到正常工作模式 */
    s_bus->delay_ms(ACC_ACTIVE_DELAY_MS);    /* 等 1 ms（手册要求 ≥1 ms）才可写配置 */

    /* 配置并回读校验 */
    acc_write_reg(REG_ACC_CONF, BMI088_ACC_CONF_VAL); /* 写 0x40：Normal 滤波 + 800 Hz 输出（值 0xAB） */
    acc_write_reg(REG_ACC_RANGE, BMI088_ACC_RANGE_6G); /* 写 0x41：±6 g 量程（值 1） */
    if (acc_read_reg(REG_ACC_CONF) != BMI088_ACC_CONF_VAL) { err |= BMI088_ERR_ACC_CFG; } /* 读回 0x40 对比，对不上记错误位 */
    if (acc_read_reg(REG_ACC_RANGE) != BMI088_ACC_RANGE_6G) { err |= BMI088_ERR_ACC_CFG; } /* 读回 0x41 对比，对不上记同一错误位 */

    /*--- 2. 陀螺仪：SPI 模式不需要伪读，直接查 ID ---*/
    id = gyro_read_reg(REG_GYRO_CHIP_ID);    /* 读 0x00，应为 0x0F */
    if (id != GYRO_CHIP_ID_VALUE)            /* 不对就先软复位再查 */
    {
        gyro_write_reg(REG_GYRO_SOFTRESET, SW_RESET_VALUE); /* 写 0xB6 复位陀螺仪全部寄存器 */
        s_bus->delay_ms(GYRO_RESET_DELAY_MS); /* 等 35 ms（手册：30 ms） */
        id = gyro_read_reg(REG_GYRO_CHIP_ID); /* 复位后再读一次 WhoAmI */
    }
    if (id != GYRO_CHIP_ID_VALUE) { err |= BMI088_ERR_GYRO_ID; } /* 两次都错，记下"陀螺仪 ID 错" */

    gyro_write_reg(REG_GYRO_SOFTRESET, SW_RESET_VALUE); /* 统一再软复位一次，保证从干净状态写配置 */
    s_bus->delay_ms(GYRO_RESET_DELAY_MS);   /* 手册：30 ms */

    gyro_write_reg(REG_GYRO_RANGE, BMI088_GYRO_RANGE_2000DPS);   /* 写 0x0F：量程 ±2000 °/s（与头文件换算系数对应） */
    gyro_write_reg(REG_GYRO_BANDWIDTH, BMI088_GYRO_BW_2000_230HZ); /* 写 0x10：2000 Hz 输出 / 230 Hz 滤波（只写低 3 位） */
    gyro_write_reg(REG_GYRO_LPM1, 0x00u);   /* 写 0x11：正常模式（非挂起） */
    gyro_write_reg(REG_GYRO_INT_CTRL, 0x80u); /* 写 0x15：使能 new-data 中断产生（与参考工程一致，本驱动不用中断脚） */

    /* 回读校验：GYRO_BANDWIDTH 的 bit7 只读恒为 1（手册 §5.5.6 注），比较时屏蔽 */
    if (gyro_read_reg(REG_GYRO_RANGE) != BMI088_GYRO_RANGE_2000DPS) { err |= BMI088_ERR_GYRO_CFG; } /* 读回 0x0F 对比 */
    if ((gyro_read_reg(REG_GYRO_BANDWIDTH) & 0x7Fu) != BMI088_GYRO_BW_2000_230HZ) { err |= BMI088_ERR_GYRO_CFG; } /* 读回 0x10 并只比低 7 位 */
    if (gyro_read_reg(REG_GYRO_LPM1) != 0x00u) { err |= BMI088_ERR_GYRO_CFG; } /* 读回 0x11 应为 0 */

    return err;                             /* 把所有检出的错误位一起交回调用方 */
}

void BMI088_WhoAmI(uint8_t *acc_id, uint8_t *gyro_id) /* 调试接口：分别读两颗芯片的 ID，可传 NULL 只读其一 */
{
    if (!s_delay_ok()) { if (acc_id) { *acc_id = 0u; } if (gyro_id) { *gyro_id = 0u; } return; } /* 没初始化过：写 0 并返回，避免解引用空指针 */
    if (acc_id)  { *acc_id  = acc_read_reg(REG_ACC_CHIP_ID); }  /* 读加速度计 ID（应 0x1E）；指针为空则跳过 */
    if (gyro_id) { *gyro_id = gyro_read_reg(REG_GYRO_CHIP_ID); } /* 读陀螺仪 ID（应 0x0F）；指针为空则跳过 */
}

/*===========================================================================
 * 读数：一次突发读完三轴（加速度 6 字节、陀螺 8 字节含 ID、温度 2 字节）
 *=========================================================================*/
uint8_t BMI088_ReadRaw(BMI088_Raw_t *raw)  /* 读原始计数：把 16 个字节拼成 7 个 int16 */
{
    uint8_t buf[8];                        /* 本次读操作的临时缓冲（陀螺一次要 8 字节，取最大长度） */

    if (!s_delay_ok() || raw == 0) { return BMI088_ERR_BUS; } /* 未初始化或输出指针为空：直接报总线错误 */

    /* 加速度计：0x12 起 6 字节，小端 */
    acc_read_burst(REG_ACC_XOUT_L, buf, 6u); /* 突发读 0x12~0x17 进 buf[0..5] */
    raw->acc_x = (int16_t)(((uint16_t)buf[1] << 8) | buf[0]); /* X：先转无符号再左移，防符号位干扰；小端 = 高字节在前拼接 */
    raw->acc_y = (int16_t)(((uint16_t)buf[3] << 8) | buf[2]); /* Y：buf[3] 是高 8 位，buf[2] 是低 8 位 */
    raw->acc_z = (int16_t)(((uint16_t)buf[5] << 8) | buf[4]); /* Z：buf[5] 高 8 位，buf[4] 低 8 位，最后整体强转为有符号 */

    /* 陀螺仪：0x00 起 8 字节（[0]=ID, [1]保留, [2..7]=X/Y/Z 小端） */
    gyro_read_burst(REG_GYRO_CHIP_ID, buf, 8u); /* 突发读 0x00~0x07；首字节同时充当帧校验 */
    if (buf[0] != GYRO_CHIP_ID_VALUE) { return BMI088_ERR_GYRO_FRAME; } /* 首字节不是 0x0F → 这次读的 8 字节不可信，整帧丢弃 */
    raw->gyro_x = (int16_t)(((uint16_t)buf[3] << 8) | buf[2]); /* 陀螺 X：buf[2]低 / buf[3]高 */
    raw->gyro_y = (int16_t)(((uint16_t)buf[5] << 8) | buf[4]); /* 陀螺 Y：buf[4]低 / buf[5]高 */
    raw->gyro_z = (int16_t)(((uint16_t)buf[7] << 8) | buf[6]); /* 陀螺 Z：buf[6]低 / buf[7]高 */

    /* 温度：0x22/0x23，11 bit 有符号，高 3 位对齐在 MSB */
    acc_read_burst(REG_ACC_TEMP_MSB, buf, 2u); /* 读 2 字节：buf[0]=MSB、buf[1]=LSB */
    {
        int16_t t = (int16_t)(((uint16_t)buf[0] << 3) | (uint16_t)(buf[1] >> 5)); /* 拼 11 位：MSB 放低 11 位的高 8 位位置，LSB 取最高 3 位 */
        if (t > 1023) { t = (int16_t)(t - 2048); } /* 11 位补码转有符号：>1023 说明是负数，减 2048 得负值 */
        raw->temp_raw = t;                 /* 存原始温度计数（-1024…1023） */
    }

    return BMI088_OK;                      /* 全部读完且帧校验通过 */
}

uint8_t BMI088_Read(BMI088_Data_t *out)    /* 读 + 换算：输出物理量（m/s²、rad/s、°C） */
{
    BMI088_Raw_t r;                        /* 暂存原始计数 */
    uint8_t err;                           /* 暂存 ReadRaw 的错误码 */

    if (out == 0) { return BMI088_ERR_BUS; } /* 输出指针为空，直接报错 */
    err = BMI088_ReadRaw(&r);              /* 先完整读出一组原始值 */
    if (err != BMI088_OK) { return err; }  /* 读取失败则原样返回错误，此时 out 不被写脏 */

    out->acc_x = (float)r.acc_x * BMI088_ACC_LSB_TO_MPS2; /* X 加速度：计数 × (m/s² per LSB) → m/s² */
    out->acc_y = (float)r.acc_y * BMI088_ACC_LSB_TO_MPS2; /* Y 加速度：同上 */
    out->acc_z = (float)r.acc_z * BMI088_ACC_LSB_TO_MPS2; /* Z 加速度：同上；静止时应接近 ±9.8（取决于安装朝向） */
    out->gyro_x = (float)r.gyro_x * BMI088_GYRO_LSB_TO_RADS; /* X 角速度：计数 × (rad/s per LSB) → rad/s */
    out->gyro_y = (float)r.gyro_y * BMI088_GYRO_LSB_TO_RADS; /* Y 角速度：同上 */
    out->gyro_z = (float)r.gyro_z * BMI088_GYRO_LSB_TO_RADS; /* Z 角速度：同上，绕竖直轴的自转就是它 */
    out->temp_c = (float)r.temp_raw * BMI088_TEMP_LSB_TO_CENTI + BMI088_TEMP_OFFSET_C; /* 温度：计数×0.125 °C + 23 °C */
    return BMI088_OK;                      /* 成功 */
}

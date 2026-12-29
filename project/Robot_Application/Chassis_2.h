#ifndef __Chassis_2__
#define __Chassis_2__

#include"Chassis.h"

/*---- 力控参数(这些宏主要与由速度转变力矩的公式有关) ----*/

#define CHASSIS_WEIGHT          0.0f     /* kg，整车含电池，需称重 */
#define g                       9.8f
#define CHASSIS_J_Z             0.0f     /* kg·m²，绕 z 轴转动惯量 */
#define CHASSIS_KV              0.0f     /* 1/s，平移速度环带宽，时间常数 0.5s */
#define CHASSIS_KW              0.0f     /* 1/s，旋转速度环带宽，时间常数 0.1s */
#define CHASSIS_KP_WHEEL        0.0f     /* 电流/RPM，轮级保安 P，前馈量级的 10~20% */
#define WHEEL_FORCE_PER_AMP     1.807f                                   /* N/A：3 N·m ÷ 20 A ÷ 0.083 m */
#define C620_CMD_PER_AMP        (16384.0f / 20.0f)                       /* 819.2 counts/A，满量程不是16000 */
#define WHEEL_FORCE_PER_CMD     (WHEEL_FORCE_PER_AMP / C620_CMD_PER_AMP) /* N/count ≈ 2.2058e-3 */
#define WHEEL_CMD_PER_N         (1.0f / WHEEL_FORCE_PER_CMD)             /* counts/N ≈ 453.35 */
#define CHASSIS_FORCE_MAX       35.0f    /* N，单轮切向力上限 */
#define CHASSIS_CMD_MAX         16000.0f /* 电流指令限幅，C620 满量程 16384 */
#define CHASSIS_ALLOC_K         0.3535f  /* = 1/4cos45 ，力分配系数 ，把整车所需力分解成每个轮向切力*/

/*---- 补偿力参数 ----*/
#define CHASSIS_HEIGHT          0.0f      /* m,车重心离接地面的高度 */
#define CHASSIS_LENGTH          0.0f      /* m,车的长度的一半(假设车为正方形)*/
/*角度的值的正负得靠陀螺仪*/
#define CHASSIS_TAN             0.0f      /* 斜坡倾斜角度的正切值(实际角度要测量)*/
#define CHASSIS_SIN             0.0f      /* 斜坡倾斜角度的正弦值(实际角度要测量)*/
#define CHASSIS_COS             0.0f      /* 斜坡倾斜角度的余弦值(实际角度要测量)*/
#define ROTATE_TAN              0.0f      /* 旋转角度的正切值(实际角度要测量)（与x轴的夹角力的方向是牵引力）*/
#define ROTATE_SIN              0.0f      /* 旋转角度的正弦值(实际角度要测量)*/
#define ROTATE_COS              0.0f      /* 旋转角度的余弦值(实际角度要测量)*/






#endif


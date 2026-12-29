#ifndef __Chassis__
#define __Chassis__

#include<main.h>
#include"PID.h"

/*---- 底盘参数定义 ----*/
#define cos45 0.707f
#define sin45 0.707f
#define Chassis_R_Distance 0.196f//轮到车心得距离（r）
#define Robo_Vx_MaxSpeed   10.0f
#define Robo_Vy_MaxSpeed   10.0f
#define Robo_Wz_MaxSpeed   10.0f
#define Chassis_Wheel_Radius (0.166f/2.0f)//轮半径（s）
#define Motor_S3508_Reduction 15.7647f
#define PI 3.14159f
#define Chassis_RPM_to_m_s (2*PI*Chassis_Wheel_Radius/60.0f/Motor_S3508_Reduction)  //底盘RPM转换成m/s的系数--1rpm即每分钟转1圈
#define Chassis_Acc       3.0f   //底盘加速度
#define angle_to_rad      0.01745329f  //角度转成弧度 Π/180

/*---- 底盘pid参数 ----*/
#define Chassis_pid_kp 5.0f
#define Chassis_pid_ki 0.0f
#define Chassis_pid_kd 0.0f
#define Chassis_pid_I_Output_Max 0.0f
#define Chassis_pid_Output_Max 16000.0f

/*---- 底盘运动状态枚举定义 ----*/
typedef enum 
{
    Chassis_OFF = 0,        //停机
    Chassis_STATIC = 1,     //静止,只平移
    Chassis_FOLLOW = 2,     //底盘跟随云台
    Chassis_F_SIDE = 3,
    Chassis_SPIN = 4,       //小陀螺
    Chassis_DASH = 5
} Chassis_State_EnumTypedef;

/*---- 底盘数据结构体定义 ----*/
typedef struct
{
    /*---- 底盘运动状态 ----*/
    Chassis_State_EnumTypedef State;

    float Power_Max;

    /*---- 底盘速度设置 ----*/
    float Gimbal_Vx_Target;
    float Gimbal_Vy_Target;
    float Gimbal_Wz_Target;
    float Chassis_Vx_Set;
    float Chassis_Vy_Set;                      
    float Chassis_Wz_Set; 

    float Odometer_Chassis_Vx;
    float Odometer_Chassis_Vy;
    float Odometer_Chassis_Wz;

    uint32_t Odometer_DWT_Count;

    /*---- 底盘力参数设置 ----*/
    float Chassis_Fx;     //x方向上的力
    float Chassis_Fy;
    float Chassis_T;       //z方向上的转矩

    /*---- yaw与机械中值偏差角度 ----*/
    float Yaw_ErrAngle;

    /*---- 各个轮解算后的速度和力 ----*/
    float MotorID_SpeedSet[4];
    float MotorID_Force[4];

    /*---- 各个轮在斜坡上是与重心的距离 ----*/
    float MotorID_Distance[4];
    float MotorID_Coefficient[4];

    /*---- PID结构体 ----*/
    PID_Struct_TypeDef Gimbal_Vx_PID_Struct;
    PID_Struct_TypeDef Gimbal_Vy_PID_Struct;
    PID_Struct_TypeDef Gimbal_Wz_PID_Struct;
    PID_Struct_TypeDef Energy_Buffer_PID_Struct;
    PID_Struct_TypeDef MotorID_PID_Struct[4];  

}Chassis_Control_StructTypeDef;

extern Chassis_Control_StructTypeDef Chassis_Control_Struct;

#endif


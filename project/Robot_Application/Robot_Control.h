#ifndef __Robot_Control__
#define __Robot_Control__

#include<main.h>
#include"Chassis.h"
#include"Gimbal.h"

/*---- 操控方式枚举定义 ----*/
typedef enum
{
    none = 0,
    Joystick,                              //摇杆
    KeyboardMouse,
    Customer
} Robo_Controler_EnumTypedef;

/*---- 机器人整体数据状态结构体定义 ----*/
typedef struct
{
   uint8_t Robo_Enable;                    //是否启动机器人
   Robo_Controler_EnumTypedef Controler;   //控制方式
   float Smooth_Start_K;                   //平滑启动比例
   
   float Robo_Target_Vx;                   //相对云台的前后速度
   float Robo_Target_Vy;                   //相对云台的左右速度
   float Robo_Target_Wz;                   //相对云台的旋转速度
   float Robo_Target_Yaw;                  //云台目标Yaw值
   float Robo_Target_Pitch;                //云台目标Pitch值

   float Robo_Target_Vx_Last;              //上一次相对云台的前后速度
   float Robo_Target_Vy_Last;              //上一次相对云台的左右速度
   float Robo_Target_Wz_Last;              //上一次相对云台的旋转速度
   float Robo_Target_Yaw_Last;             //上一次云台目标Yaw值
   float Robo_Target_Pitch_Last;           //上一次云台目标Pitch值

   float Yaw_Err;                          //云台相对底盘的角度差值[-180 ~ +180]

   Gimbal_State_EnumTypedef Gimbal_State;  //云台状态
   Chassis_State_EnumTypedef Chassis_State;//底盘运动状态

   uint8_t SPIN_Direction_Flag;            //小陀螺旋转方向标志位（1表示正转，0表示逆转）
   uint8_t Chassis_Follow_45_Direction_Flag;//底盘跟随云台偏移方向标志位

   uint8_t Refresh_UI_Flag;                //刷新UI标志位

   uint8_t Chassis_Speed_Level;            //底盘速度等级(现在暂时设置等级恒为1)
}RoboControl_StructTypeDef;

extern RoboControl_StructTypeDef RoboControl_Struct;

/*---- 根据底盘运动状态得到Wz ----*/
void Get_Chassis_Wz(void);

/*---- 遥控器控制 ----*/
void RemoteControl_Float(void);
void RemoteControl_Bool(void);

void Robo_Stop(void);
void Robo_Restart(void);

#endif

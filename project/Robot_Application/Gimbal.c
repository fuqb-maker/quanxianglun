#include "Gimbal.h"
#include "CAN.h"
#include "Robot_Control.h"
#include "Motor_Driver.h"
#include "Motor_DAMIAO_Driver.h"
#include "math.h"

/*---- 云台结构体 ----*/
Gimbal_Control_StructTypeDef Gimbal_Control_Struct; 
void Gimbal_Task(void const * argument)
{
    /*---- PID初始化 ----*/
    PID_Init(&Gimbal_Control_Struct.Yaw_Angle_PID_Struct,    10,   0,    0,   0,    0,    150);
    PID_Init(&Gimbal_Control_Struct.Yaw_Speed_PID_Struct,    20,   0,    0,   0,  1200, 16384);
    //PID_Init(&Gimbal_Control_Struct.Pitch_Angle_PID_Struct,  10,   0,    150,   0,    0,    50);
    //PID_Init(&Gimbal_Control_Struct.Pitch_Speed_PID_Struct,  250,  3,    0,     300,  4000, 16384);

    /*---- yaw电机清错使能 ----*/
    Motor_DM_CMD_ClearErr(&Gimbal_Yaw_CAN, Gimbal_Yaw_Send_CAN_ID);
    osDelay(2);
    Motor_DM_CMD_Enable(&Gimbal_Yaw_CAN, Gimbal_Yaw_Send_CAN_ID);

    for(;;)
    {
/*---- 1) 云台世界朝向 = 底盘偏航(IMU) + 云台相对底盘角（连续角，单位 °）----*/
    float yaw_world = INS.Yaw_Total_Deg + (Motor.Yaw.Total_Angle - Gimbal_Median_Yaw) * GIMBAL_SIGN;  //云台世界朝向

/*---- 2) 角度误差折到 ±180°；角度环输出 = 目标世界角速度（°/s）----*/
    float yaw_err = RoboControl_Struct.Robo_Target_Yaw - yaw_world;                                   //摇杆目标减实际世界角
    //折叠
    yaw_err = fmodf(yaw_err + 180.0f, 360.0f);   //（-360~+360）
    if (yaw_err < 0.0f) { yaw_err += 360.0f; } yaw_err -= 180.0f;
    //存放数据
    Gimbal_Control_Struct.Yaw_Err      = yaw_err;
    Gimbal_Control_Struct.Yaw_Feedback = yaw_world;
    Gimbal_Control_Struct.Yaw_Target   = RoboControl_Struct.Robo_Target_Yaw;
    RoboControl_Struct.Yaw_Err         = yaw_err;
    //角度环
    PID_Position_Calculate(&Gimbal_Control_Struct.Yaw_Angle_PID_Struct, yaw_err, 0.0f);

/*---- 3) 速度环反馈：云台世界角速度 = 底盘角速度 + 云台相对角速度（1 rpm = 6 °/s）----*/
    float rate_world = INS.Yaw_Rate_Rad * 57.29578f+ Motor.Yaw.Speed_RPM * 6.0f * GIMBAL_SIGN;        //云台世界角速度实测
    PID_Position_Calculate(&Gimbal_Control_Struct.Yaw_Speed_PID_Struct,Gimbal_Control_Struct.Yaw_Angle_PID_Struct.Output, rate_world);

/*---- 4) 全部就绪才出力矩（MIT：KP=KD=0 即纯力矩），否则给 0 ----*/
    if (RoboControl_Struct.Robo_Enable && INS.Cal_Done && INS.Gyro_Online && Motor.Yaw.If_Online)
    {
        
        if (Gimbal_Control_Struct.If_Setting_Zero)
        {
            Motor_DM_CMD_SetZero(&Gimbal_Yaw_CAN, Gimbal_Yaw_Send_CAN_ID);
            Motor.Yaw.Round = 0;                        /* 电机设零后，软件总角度同步归零 */
        }
        else
        {
            Motor_DM_CMD_MIT(&Gimbal_Yaw_CAN, Gimbal_Yaw_Send_CAN_ID, 0, 0, 0, 0, Gimbal_Control_Struct.Yaw_Speed_PID_Struct.Output);
        }
    }
        else
        {
        
            Gimbal_Control_Struct.Yaw_Speed_PID_Struct.I_Output   = 0.0f;   /* 未就绪：积分归零，下拍从 0 起算 */
            Gimbal_Control_Struct.Yaw_Speed_PID_Struct.Error_Last = 0.0f;   /* 以后开 Kd 才用得上 */
            Motor_DM_CMD_MIT(&Gimbal_Yaw_CAN, Gimbal_Yaw_Send_CAN_ID, 0, 0, 0, 0, 0);
        }

/*---- yaw电机重发 ----*/
        if (Motor.Yaw.If_Online == 0u)
{
    static uint32_t t_en = 0u;
    uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - t_en) >= 200u)
    {
        t_en = now;
        Motor_DM_CMD_ClearErr(&Gimbal_Yaw_CAN, Gimbal_Yaw_Send_CAN_ID);
        osDelay(1); 
        Motor_DM_CMD_Enable(&Gimbal_Yaw_CAN, Gimbal_Yaw_Send_CAN_ID);
    }
}

    osDelay(1);
    }
}
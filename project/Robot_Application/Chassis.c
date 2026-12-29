#include"Chassis.h"
#include"Robot_Control.h"
#include"Motor_DJI_Driver.h"
#include"CAN.h"
#include"math.h"


/*---- 底盘控制数据结构体 ----*/
Chassis_Control_StructTypeDef Chassis_Control_Struct;

/*
底盘任务函数
*/
void Chassis_Task(void const * argument)
{
    osDelay(1000);
    /*---- 底盘PID参数初始化 ----*/
    PID_Init(&Chassis_Control_Struct.MotorID_PID_Struct[0], Chassis_pid_kp, Chassis_pid_ki, Chassis_pid_kd, 0, Chassis_pid_I_Output_Max, Chassis_pid_Output_Max);
    PID_Init(&Chassis_Control_Struct.MotorID_PID_Struct[1], Chassis_pid_kp, Chassis_pid_ki, Chassis_pid_kd, 0, Chassis_pid_I_Output_Max, Chassis_pid_Output_Max);
    PID_Init(&Chassis_Control_Struct.MotorID_PID_Struct[2], Chassis_pid_kp, Chassis_pid_ki, Chassis_pid_kd, 0, Chassis_pid_I_Output_Max, Chassis_pid_Output_Max);
    PID_Init(&Chassis_Control_Struct.MotorID_PID_Struct[3], Chassis_pid_kp, Chassis_pid_ki, Chassis_pid_kd, 0, Chassis_pid_I_Output_Max, Chassis_pid_Output_Max);

    PID_Init(&Chassis_Control_Struct.Gimbal_Vx_PID_Struct, 0.1f, 0.01f, 1, 0, 0.2f*Robo_Vx_MaxSpeed, Robo_Vx_MaxSpeed);
    PID_Init(&Chassis_Control_Struct.Gimbal_Vy_PID_Struct, 0.1f, 0.01f, 1, 0, 0.2f*Robo_Vy_MaxSpeed, Robo_Vy_MaxSpeed);
    PID_Init(&Chassis_Control_Struct.Gimbal_Wz_PID_Struct, 0.1f, 0.01f, 1, 0, 0.2f*Robo_Wz_MaxSpeed, Robo_Wz_MaxSpeed);
    
    //PID_Init(&Chassis_Control_Struct.Energy_Buffer_PID_Struct, Energy_PID_Kp, Energy_PID_Ki, Energy_PID_Kd, 0, Energy_PID_I_Output_Max, Energy_PID_Output_Max);


    for(;;)
    {
        //看看从上一圈循环到现在，实际过去了多少秒
        float Dt = DWT_GetDeltaT(&Chassis_Control_Struct.Odometer_DWT_Count);

        /*---- 运动学正解算[全向轮] (矩阵中的s已经在Chassis_RPM_to_m_s中) ----*/
        Chassis_Control_Struct.Odometer_Chassis_Vx=(Chassis_RPM_to_m_s*0.25f)*( 2*cos45)*(-Motor.Chassis1.Speed_RPM + Motor.Chassis2.Speed_RPM - Motor.Chassis3.Speed_RPM + Motor.Chassis4.Speed_RPM);
        Chassis_Control_Struct.Odometer_Chassis_Vy=(Chassis_RPM_to_m_s*0.25f)*( 2*sin45)*( Motor.Chassis1.Speed_RPM + Motor.Chassis2.Speed_RPM - Motor.Chassis3.Speed_RPM - Motor.Chassis4.Speed_RPM);
        Chassis_Control_Struct.Odometer_Chassis_Wz=(Chassis_RPM_to_m_s*0.25f)*( Motor.Chassis1.Speed_RPM + Motor.Chassis2.Speed_RPM + Motor.Chassis3.Speed_RPM + Motor.Chassis4.Speed_RPM)/Chassis_R_Distance;
        

        /*---- 平滑启动 ----*/
        float Step_V = Dt * Chassis_Acc;                       // 本圈线速度最大增量 (m/s)
        float Step_W = Dt * Chassis_Acc / Chassis_R_Distance;  // 本圈角速度最大增量 (rad/s)

        if      (RoboControl_Struct.Robo_Target_Vx > Chassis_Control_Struct.Chassis_Vx_Set + Step_V) Chassis_Control_Struct.Chassis_Vx_Set += Step_V;
        else if (RoboControl_Struct.Robo_Target_Vx < Chassis_Control_Struct.Chassis_Vx_Set - Step_V) Chassis_Control_Struct.Chassis_Vx_Set -= Step_V;
        else                                                                                            
        Chassis_Control_Struct.Chassis_Vx_Set  = RoboControl_Struct.Robo_Target_Vx;

        if      (RoboControl_Struct.Robo_Target_Vy > Chassis_Control_Struct.Chassis_Vy_Set + Step_V) Chassis_Control_Struct.Chassis_Vy_Set += Step_V;
        else if (RoboControl_Struct.Robo_Target_Vy < Chassis_Control_Struct.Chassis_Vy_Set - Step_V) Chassis_Control_Struct.Chassis_Vy_Set -= Step_V;
        else
        Chassis_Control_Struct.Chassis_Vy_Set  = RoboControl_Struct.Robo_Target_Vy;

        if      (RoboControl_Struct.Robo_Target_Wz > Chassis_Control_Struct.Chassis_Wz_Set + Step_W) Chassis_Control_Struct.Chassis_Wz_Set += Step_W;
        else if (RoboControl_Struct.Robo_Target_Wz < Chassis_Control_Struct.Chassis_Wz_Set - Step_W) Chassis_Control_Struct.Chassis_Wz_Set -= Step_W;
        else                                                                                            
        Chassis_Control_Struct.Chassis_Wz_Set  = RoboControl_Struct.Robo_Target_Wz;

        /*---- 使云台正方向为左摇杆正方向 ----*/
            float Vx_c = Chassis_Control_Struct.Chassis_Vx_Set;  //车体坐标系下的底盘
            float Vy_c = Chassis_Control_Struct.Chassis_Vy_Set;
            float rel_yaw=(Motor.Yaw.Total_Angle - Gimbal_Median_Yaw) * GIMBAL_SIGN;
            float th = rel_yaw * angle_to_rad;      //底盘偏航角：度 → rad 
            float c = cosf(th), s = sinf(th);
            float Vx_f = Vx_c, Vy_f = Vy_c;       
            /*旋转矩阵(由摇杆给出的再世界坐标系上的速度方向，旋转对应到车体应当有的速度)*/            
            Vx_c =  c * Vx_f - s * Vy_f;                     //世界坐标系 → 车体系：R(−θ)
            Vy_c =  s * Vx_f + c * Vy_f;
        

        /*---- 运动学逆解算[全向轮] ----*/
       Chassis_Control_Struct.MotorID_SpeedSet[0]=(-cos45*Vx_c) + ( sin45*Vy_c) + (Chassis_R_Distance*Chassis_Control_Struct.Chassis_Wz_Set);
       Chassis_Control_Struct.MotorID_SpeedSet[1]=( cos45*Vx_c) + ( sin45*Vy_c) + (Chassis_R_Distance*Chassis_Control_Struct.Chassis_Wz_Set);
       Chassis_Control_Struct.MotorID_SpeedSet[2]=(-cos45*Vx_c) + (-sin45*Vy_c) + (Chassis_R_Distance*Chassis_Control_Struct.Chassis_Wz_Set);
       Chassis_Control_Struct.MotorID_SpeedSet[3]=( cos45*Vx_c) + (-sin45*Vy_c) + (Chassis_R_Distance*Chassis_Control_Struct.Chassis_Wz_Set);
    

        /*---- PID计算得到每个电机的电流值 ----*/
        PID_Position_Calculate(&Chassis_Control_Struct.MotorID_PID_Struct[0], Chassis_Control_Struct.MotorID_SpeedSet[0] / Chassis_RPM_to_m_s, Motor.Chassis1.Speed_RPM);
        PID_Position_Calculate(&Chassis_Control_Struct.MotorID_PID_Struct[1], Chassis_Control_Struct.MotorID_SpeedSet[1] / Chassis_RPM_to_m_s, Motor.Chassis2.Speed_RPM);
        PID_Position_Calculate(&Chassis_Control_Struct.MotorID_PID_Struct[2], Chassis_Control_Struct.MotorID_SpeedSet[2] / Chassis_RPM_to_m_s, Motor.Chassis3.Speed_RPM);
        PID_Position_Calculate(&Chassis_Control_Struct.MotorID_PID_Struct[3], Chassis_Control_Struct.MotorID_SpeedSet[3] / Chassis_RPM_to_m_s, Motor.Chassis4.Speed_RPM);
        

        /*---- 发送电流参数 ----*/
        if(RoboControl_Struct.Robo_Enable) 
        {
            Motor_DJI_SendCurrent(&Chassis_Motor_CAN, Chassis_Motor_Send_CAN_ID,    
                                  Chassis_Control_Struct.MotorID_PID_Struct[0].Output,
                                  Chassis_Control_Struct.MotorID_PID_Struct[1].Output,
                                  Chassis_Control_Struct.MotorID_PID_Struct[2].Output,
                                  Chassis_Control_Struct.MotorID_PID_Struct[3].Output);
        }
        else 
        {
           for (int i = 0; i < 4; i++)
            {
                Chassis_Control_Struct.MotorID_PID_Struct[i].I_Output  = 0;   // 清积分，防再使能台阶
                Chassis_Control_Struct.MotorID_PID_Struct[i].Output    = 0;
                Chassis_Control_Struct.MotorID_PID_Struct[i].Error_Last = 0;  // 防微分项跳变
                Chassis_Control_Struct.MotorID_PID_Struct[i].Target_Last = 0;
            }
            Motor_DJI_SendCurrent(&Chassis_Motor_CAN, Chassis_Motor_Send_CAN_ID, 0, 0, 0, 0);   
        }                                                                    
        
        osDelay(1);
    }
    
    
}

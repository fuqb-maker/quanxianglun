#include"Chassis_2.h"
#include"Robot_Control.h"
#include"Motor_DJI_Driver.h"
#include"CAN.h"
#include<math.h>

Chassis_Control_StructTypeDef Chassis_2_Control_Struct;

/*---- 加入力控底盘的部分，还缺阻力补偿，需要最小二乘法以及数据拟合 暂时放放搞速控的遥控去----*/

/*速度转力
void V_to_N(void)
{
    Chassis_2_Control_Struct.Chassis_Fx=CHASSIS_WWEIGHT*CHASSIS_KV*(Chassis_2_Control_Struct.Chassis_Vx_Set-Chassis_2_Control_Struct.Odometer_Chassis_Vx);
    Chassis_2_Control_Struct.Chassis_Fy=CHASSIS_WWEIGHT*CHASSIS_KV*(Chassis_2_Control_Struct.Chassis_Vy_Set-Chassis_2_Control_Struct.Odometer_Chassis_Vy);
    Chassis_2_Control_Struct.Chassis_T =CHASSIS_J_Z*CHASSIS_KW*(Chassis_2_Control_Struct.Chassis_Wz_Set-Chassis_2_Control_Struct.Odometer_Chassis_Wz);

}*/


void Chassis_2_Task(void)
{
    PID_Init(&Chassis_2_Control_Struct.MotorID_PID_Struct[0], Chassis_pid_kp, Chassis_pid_ki, Chassis_pid_kd, 0, Chassis_pid_I_Output_Max, Chassis_pid_Output_Max);
    PID_Init(&Chassis_2_Control_Struct.MotorID_PID_Struct[1], Chassis_pid_kp, Chassis_pid_ki, Chassis_pid_kd, 0, Chassis_pid_I_Output_Max, Chassis_pid_Output_Max);
    PID_Init(&Chassis_2_Control_Struct.MotorID_PID_Struct[2], Chassis_pid_kp, Chassis_pid_ki, Chassis_pid_kd, 0, Chassis_pid_I_Output_Max, Chassis_pid_Output_Max);
    PID_Init(&Chassis_2_Control_Struct.MotorID_PID_Struct[3], Chassis_pid_kp, Chassis_pid_ki, Chassis_pid_kd, 0, Chassis_pid_I_Output_Max, Chassis_pid_Output_Max);

    PID_Init(&Chassis_2_Control_Struct.Gimbal_Vx_PID_Struct, 0.1f, 0.01f, 1, 0, 0.2f*Robo_Vx_MaxSpeed, Robo_Vx_MaxSpeed);
    PID_Init(&Chassis_2_Control_Struct.Gimbal_Vy_PID_Struct, 0.1f, 0.01f, 1, 0, 0.2f*Robo_Vy_MaxSpeed, Robo_Vy_MaxSpeed);
    PID_Init(&Chassis_2_Control_Struct.Gimbal_Wz_PID_Struct, 0.1f, 0.01f, 1, 0, 0.2f*Robo_Wz_MaxSpeed, Robo_Wz_MaxSpeed);

    for(;;)
    {

         /*---- 运动学正解算[全向轮] (矩阵中的s已经在Chassis_RPM_to_m_s中) ----*/
        Chassis_2_Control_Struct.Odometer_Chassis_Vx=(Chassis_RPM_to_m_s*0.25f)*(-2*cos45*Motor.Chassis1.Speed_RPM-2*cos45*Motor.Chassis2.Speed_RPM+2*cos45*Motor.Chassis3.Speed_RPM+2*cos45*Motor.Chassis4.Speed_RPM);
        Chassis_2_Control_Struct.Odometer_Chassis_Vy=(Chassis_RPM_to_m_s*0.25f)*(2*sin45*Motor.Chassis1.Speed_RPM-2*sin45*Motor.Chassis2.Speed_RPM-2*sin45*Motor.Chassis3.Speed_RPM+2*sin45*Motor.Chassis4.Speed_RPM);
        Chassis_2_Control_Struct.Odometer_Chassis_Wz=(Chassis_RPM_to_m_s*0.25f)*(Motor.Chassis1.Speed_RPM+Motor.Chassis2.Speed_RPM+Motor.Chassis3.Speed_RPM+Motor.Chassis4.Speed_RPM)/Chassis_R_Distance;

        Chassis_2_Control_Struct.Chassis_Vx_Set=0;
        Chassis_2_Control_Struct.Chassis_Vy_Set=0;
        Chassis_2_Control_Struct.Chassis_Wz_Set=0;

        /*---- 设定的速度转化成力 ----*/
        Chassis_2_Control_Struct.Chassis_Fx=CHASSIS_WEIGHT*CHASSIS_KV*(Chassis_2_Control_Struct.Chassis_Vx_Set-Chassis_2_Control_Struct.Odometer_Chassis_Vx);
        Chassis_2_Control_Struct.Chassis_Fy=CHASSIS_WEIGHT*CHASSIS_KV*(Chassis_2_Control_Struct.Chassis_Vy_Set-Chassis_2_Control_Struct.Odometer_Chassis_Vy);
        Chassis_2_Control_Struct.Chassis_T =CHASSIS_J_Z*CHASSIS_KW*(Chassis_2_Control_Struct.Chassis_Wz_Set-Chassis_2_Control_Struct.Odometer_Chassis_Wz);
       
        /*---- 运动学逆解算[全向轮] ----*/
        Chassis_2_Control_Struct.MotorID_SpeedSet[0]=(-cos45*Chassis_2_Control_Struct.Chassis_Vx_Set)+(sin45*Chassis_2_Control_Struct.Chassis_Vy_Set)+(Chassis_R_Distance*Chassis_2_Control_Struct.Chassis_Wz_Set);
        Chassis_2_Control_Struct.MotorID_SpeedSet[1]=(-cos45*Chassis_2_Control_Struct.Chassis_Vx_Set)+(-sin45*Chassis_2_Control_Struct.Chassis_Vy_Set)+(Chassis_R_Distance*Chassis_2_Control_Struct.Chassis_Wz_Set);
        Chassis_2_Control_Struct.MotorID_SpeedSet[2]=(cos45*Chassis_2_Control_Struct.Chassis_Vx_Set)+(-sin45*Chassis_2_Control_Struct.Chassis_Vy_Set)+(Chassis_R_Distance*Chassis_2_Control_Struct.Chassis_Wz_Set);
        Chassis_2_Control_Struct.MotorID_SpeedSet[3]=(cos45*Chassis_2_Control_Struct.Chassis_Vx_Set)+(sin45*Chassis_2_Control_Struct.Chassis_Vy_Set)+(Chassis_R_Distance*Chassis_2_Control_Struct.Chassis_Wz_Set);

        /*---- 动力学逆解算[全向轮] (如果乘上Chassis_Wheel_Radius则为力矩)----*/
        Chassis_2_Control_Struct.MotorID_Force[0]=((-cos45*Chassis_2_Control_Struct.Chassis_Fx/2)+(sin45*Chassis_2_Control_Struct.Chassis_Fy/2)+(Chassis_2_Control_Struct.Chassis_T/4/Chassis_R_Distance));
        Chassis_2_Control_Struct.MotorID_Force[1]=((-cos45*Chassis_2_Control_Struct.Chassis_Fx/2)+(-sin45*Chassis_2_Control_Struct.Chassis_Fy/2)+(Chassis_2_Control_Struct.Chassis_T/4/Chassis_R_Distance));
        Chassis_2_Control_Struct.MotorID_Force[2]=((cos45*Chassis_2_Control_Struct.Chassis_Fx/2)+(-sin45*Chassis_2_Control_Struct.Chassis_Fy/2)+(Chassis_2_Control_Struct.Chassis_T/4/Chassis_R_Distance));
        Chassis_2_Control_Struct.MotorID_Force[3]=((cos45*Chassis_2_Control_Struct.Chassis_Fx/2)+(sin45*Chassis_2_Control_Struct.Chassis_Fy/2)+(Chassis_2_Control_Struct.Chassis_T/4/Chassis_R_Distance));

        /*---- 斜坡重力补偿（记得限幅） ----*/ //p一定要记得限幅
        //重心p的原坐标是（0，0，CHASSIS_HEIGHT）
        float p_x_bianhua=CHASSIS_HEIGHT*CHASSIS_TAN; //假设后倾，重心后移的距离

        /*---- 轮子到新重心点的距离 ----*/
        Chassis_2_Control_Struct.MotorID_Distance[0]=sqrtf((CHASSIS_LENGTH+p_x_bianhua)*(CHASSIS_LENGTH+p_x_bianhua)+CHASSIS_LENGTH*CHASSIS_LENGTH);
        Chassis_2_Control_Struct.MotorID_Distance[1]=sqrtf((CHASSIS_LENGTH-p_x_bianhua)*(CHASSIS_LENGTH-p_x_bianhua)+CHASSIS_LENGTH*CHASSIS_LENGTH);
        Chassis_2_Control_Struct.MotorID_Distance[2]=sqrtf((CHASSIS_LENGTH-p_x_bianhua)*(CHASSIS_LENGTH-p_x_bianhua)+CHASSIS_LENGTH*CHASSIS_LENGTH);
        Chassis_2_Control_Struct.MotorID_Distance[3]=sqrtf((CHASSIS_LENGTH+p_x_bianhua)*(CHASSIS_LENGTH+p_x_bianhua)+CHASSIS_LENGTH*CHASSIS_LENGTH);

        float Coefficient_sum=1/Chassis_2_Control_Struct.MotorID_Distance[0]+1/Chassis_2_Control_Struct.MotorID_Distance[1]+1/Chassis_2_Control_Struct.MotorID_Distance[2]+1/Chassis_2_Control_Struct.MotorID_Distance[3];

        /*---- 斜坡补偿分配系数 ----*/
        Chassis_2_Control_Struct.MotorID_Coefficient[0]=1/Chassis_2_Control_Struct.MotorID_Distance[0]/Coefficient_sum;
        Chassis_2_Control_Struct.MotorID_Coefficient[1]=1/Chassis_2_Control_Struct.MotorID_Distance[1]/Coefficient_sum;
        Chassis_2_Control_Struct.MotorID_Coefficient[2]=1/Chassis_2_Control_Struct.MotorID_Distance[2]/Coefficient_sum;
        Chassis_2_Control_Struct.MotorID_Coefficient[3]=1/Chassis_2_Control_Struct.MotorID_Distance[3]/Coefficient_sum;

        float xiepo_Force=CHASSIS_WEIGHT*g*CHASSIS_SIN;//斜坡要补偿的总力
        float xiepo_Fx=xiepo_Force*ROTATE_COS;
        float xiepo_Fy=xiepo_Force*ROTATE_SIN;

        /*---- 运动学解算后的力再加上斜坡补偿到对应轮组的力 ----*/
        Chassis_2_Control_Struct.MotorID_Force[0]+=(-xiepo_Fx*Chassis_2_Control_Struct.MotorID_Coefficient[0]/cos45)+(xiepo_Fy*Chassis_2_Control_Struct.MotorID_Coefficient[0]/sin45);
        Chassis_2_Control_Struct.MotorID_Force[1]+=(-xiepo_Fx*Chassis_2_Control_Struct.MotorID_Coefficient[1]/cos45)+(-xiepo_Fy*Chassis_2_Control_Struct.MotorID_Coefficient[1]/sin45);
        Chassis_2_Control_Struct.MotorID_Force[2]+=(xiepo_Fx*Chassis_2_Control_Struct.MotorID_Coefficient[2]/cos45)+(-xiepo_Fy*Chassis_2_Control_Struct.MotorID_Coefficient[2]/sin45);
        Chassis_2_Control_Struct.MotorID_Force[3]+=(xiepo_Fx*Chassis_2_Control_Struct.MotorID_Coefficient[3]/cos45)+(xiepo_Fy*Chassis_2_Control_Struct.MotorID_Coefficient[3]/sin45);



        /*---- 力->电流 ----*/
        float I_cmd[4];

        float SpeedRPM[4]={Motor.Chassis1.Speed_RPM,Motor.Chassis2.Speed_RPM,Motor.Chassis3.Speed_RPM,Motor.Chassis4.Speed_RPM};

        for(int n=0;n<4;n++)
        {
            /*---- 单论切向力限幅 ----*/
            if(Chassis_2_Control_Struct.MotorID_Force[n]>CHASSIS_FORCE_MAX)  Chassis_2_Control_Struct.MotorID_Force[n]=CHASSIS_FORCE_MAX;
            if(Chassis_2_Control_Struct.MotorID_Force[n]<-CHASSIS_FORCE_MAX) Chassis_2_Control_Struct.MotorID_Force[n]=-CHASSIS_FORCE_MAX;

            float I_ff=Chassis_2_Control_Struct.MotorID_Force[n]*WHEEL_CMD_PER_N;               //前馈电流的count
            float TargetRPM=Chassis_2_Control_Struct.MotorID_SpeedSet[n]/Chassis_RPM_to_m_s;    //线速度转为转子转速
            float I_fb=CHASSIS_KP_WHEEL*(TargetRPM-SpeedRPM[n])*C620_CMD_PER_AMP;               //反馈电流的count

            I_cmd[n]=I_ff+I_fb;

            /*---- 电流限幅 ----*/
            if(I_cmd[n]>CHASSIS_CMD_MAX)  I_cmd[n]=CHASSIS_CMD_MAX;
            if(I_cmd[n]<-CHASSIS_CMD_MAX) I_cmd[n]=-CHASSIS_CMD_MAX;

        }

        /*---- 发送数据 ----*/
        RoboControl_Struct.Robo_Enable=1;
        if(RoboControl_Struct.Robo_Enable) 
        {
            Motor_DJI_SendCurrent(&Chassis_Motor_CAN, Chassis_Motor_Send_CAN_ID,    
                                  I_cmd[0],I_cmd[1],
                                  I_cmd[2],I_cmd[3]);
        }
        else 
        {
            Motor_DJI_SendCurrent(&Chassis_Motor_CAN, Chassis_Motor_Send_CAN_ID, 0, 0, 0, 0);   
        }
        osDelay(1);
    }
}

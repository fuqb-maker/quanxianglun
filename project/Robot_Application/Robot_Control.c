#include "Robot_Control.h"
#include "Remote_Control.h"
#include "math.h"

/*---- 机器人数据结构体 ----*/
RoboControl_StructTypeDef RoboControl_Struct;

/*---- 计算Wz的PID结构体 ----*/
PID_Struct_TypeDef RoboGimbal_Wz_PID_Struct;

uint32_t Robo_Task_DWT_Count;
float Robo_Task_Dt;

void Robo_Task(void *argument)
{
    /*---- Yaw参数初始化 ----*/
    RoboControl_Struct.Robo_Target_Yaw = 0;
    
    /*---- Pitch参数初始化 ----*/
    RoboControl_Struct.Robo_Target_Pitch = 0;
    
    /*---- Wz_PID初始化 ----*/
    PID_Init(&RoboGimbal_Wz_PID_Struct, 0.08, 0, 0, 0, 0, 3.0f);

    /*---- 默认模块状态 ----*/
    RoboControl_Struct.Chassis_State = Chassis_STATIC;
    //RoboControl_Struct.Shoot_State = Shoot_State_Off;
    //RoboControl_Struct.Gimbal_State = Gimbal_State_Normal;
    //RoboControl_Struct.Chassis_Speed_Level = 3;
    //RoboControl_Struct.SuperCap_State = 0;
    //缺个裁判初始化
    
    //一些暂时设置的值
    RoboControl_Struct.Controler = Joystick;
    RoboControl_Struct.Chassis_Speed_Level=1;
    RoboControl_Struct.SPIN_Direction_Flag=1;

    for(;;)
    {
        Robo_Task_Dt = DWT_GetDeltaT(&Robo_Task_DWT_Count);

         /*---- 遥控器是否连接 ----*/
        if(Remote.If_Remote_Connect)
        {   
            if(Remote.Mode == Remote_Mode_C && RoboControl_Struct.Robo_Enable == 1) Robo_Stop();   //停机
            else if(Remote.Mode == Remote_Mode_N && RoboControl_Struct.Robo_Enable == 0) Robo_Restart(); //重启
        }
        else
        {
            Robo_Stop();  //断联
        }

        /*---- 摇杆控制 ----*/
        if(RoboControl_Struct.Controler == Joystick)
        {
            RemoteControl_Float();//连续量（RemoteControl_Float()）每 2ms 都执行
            if(Remote.If_Remote_Data_New == 1)
            {
                RemoteControl_Bool();
                Remote.If_Remote_Data_New = 0; 
                //Remote_Last.If_Remote_Data_New =0;
            }
        }
        /*---- 云台限幅 ----*/
        //Limit_float(&RoboControl_Struct.Robo_Target_Pitch, Gimbal_Pitch_Limit_Up, Gimbal_Pitch_Limit_Down);
        /*===| 根据底盘运动状态得到Wz |===*/   
        Get_Chassis_Wz();
        
        //osDelay(1);

        
        /*===| 平滑启停 |===*/    
        /*if(RoboControl_Struct.Robo_Enable)
            RoboControl_Struct.Smooth_Start_K += 0.00033333f;
        else 
            RoboControl_Struct.Smooth_Start_K -= 0.001f;
        Limit_float(&RoboControl_Struct.Smooth_Start_K, 1, 0);
        */
        
        osDelay(1);
    }
}

/*---- 写入数值控制 ----*/
void RemoteControl_Float(void)//直接写目标量
{
    if(Remote.Wheel < 0.7f )//这样小陀螺时也可以平动
    {
        //左摇杆控制线速度
        RoboControl_Struct.Robo_Target_Vx = Robo_Vx_MaxSpeed * RoboControl_Struct.Chassis_Speed_Level / 5.0f * Remote.Left_X;
        RoboControl_Struct.Robo_Target_Vy = Robo_Vy_MaxSpeed * RoboControl_Struct.Chassis_Speed_Level / 5.0f * Remote.Left_Y;
        //右摇杆控制云台目标偏航角 Yaw、俯仰角 Pitch（云台篇还没改）
        RoboControl_Struct.Robo_Target_Yaw    -= Robo_Task_Dt * 130.0f * Remote.Right_X;//速率积分：Yaw 每圈减去本圈耗时 × 满杆角速度 × 摇杆量(右摇杆右打（+）→ Yaw 目标减小 → 云台右转（顺时针）)
        RoboControl_Struct.Robo_Target_Pitch  += Robo_Task_Dt * 80.0f  * Remote.Right_Y;  
    }

}

/*---- 侧滑轮控制不同模式 ----*/
void RemoteControl_Bool(void)//判定“刚按下/刚松开“
{
    //上拨摇杆——失能
    if(Remote.Wheel > 0.7f)
    {
    RoboControl_Struct.Chassis_State = Chassis_OFF;
    Robo_Stop();
    Remote.Mode=Remote_Mode_C;
    }
    //下拨摇杆——小陀螺
    if(Remote.Wheel < -0.7f)
    {
    RoboControl_Struct.Chassis_State = Chassis_SPIN;
    Remote.Mode=Remote_Mode_N;
    }
    //置中——平动(使能)
    if(Remote.Wheel < 0.7f && Remote.Wheel > -0.7f)
    {
     RoboControl_Struct.Chassis_State =Chassis_FOLLOW;
     Remote.Mode=Remote_Mode_N;
    }
}

/*---- 根据底盘运动状态得到Wz ----*/
void Get_Chassis_Wz(void)
{
   /*---- 底盘关闭 ----*/
   if(RoboControl_Struct.Chassis_State == Chassis_OFF)
   { 
       RoboControl_Struct.Robo_Target_Wz = 0;
   }

   /*---- 底盘静止 ----*/
   else if(RoboControl_Struct.Chassis_State == Chassis_STATIC)
   {
       RoboControl_Struct.Robo_Target_Wz = 0;
   }

   /*---- 底盘跟随模式 ----*/
   else if(RoboControl_Struct.Chassis_State == Chassis_FOLLOW)
   {
        if (!RoboControl_Struct.Robo_Enable || !INS.Cal_Done || !INS.Gyro_Online || !Motor.Yaw.If_Online)
      {
        RoboControl_Struct.Robo_Target_Wz = 0.0f;   /* 云台不受控时不许底盘盲追 */
      }
        else
      {
        float rel= (Motor.Yaw.Total_Angle - Gimbal_Median_Yaw) * GIMBAL_SIGN;

        rel = fmodf(rel + 180.0f, 360.0f);
        if (rel < 0.0f) rel += 360.0f;
        rel -= 180.0f;                                             /* 折到 ±180° */

        PID_Position_Calculate(&RoboGimbal_Wz_PID_Struct, rel, 0.0f);   /* 误差 = rel */
        RoboControl_Struct.Robo_Target_Wz = RoboGimbal_Wz_PID_Struct.Output;
      }
   }

   /*---- 底盘小陀螺 ----*/
   else if(RoboControl_Struct.Chassis_State == Chassis_SPIN)
   {
       /*---- 判断是否完成标定 ----*/
       if (!INS.Cal_Done || !INS.Gyro_Online) { RoboControl_Struct.Robo_Target_Wz = 0; }
       /*---- 小陀螺得到Wz,每次切换正反转 ----*/
       else if(RoboControl_Struct.SPIN_Direction_Flag)//正转
       {
           RoboControl_Struct.Robo_Target_Wz = Robo_Wz_MaxSpeed;
       }                                                         
       else 
       {
           RoboControl_Struct.Robo_Target_Wz = -Robo_Wz_MaxSpeed;
       }
       /*---- 根据档位限制旋转速度，遥控器控制状态不限制 ----*/
       RoboControl_Struct.Robo_Target_Wz = RoboControl_Struct.Robo_Target_Wz * (1.0f + RoboControl_Struct.Chassis_Speed_Level) / 8.0f;
           
       //Motor.Yaw.Round = 0;
   }
}

/*---- 关闭机器人 ----*/
void Robo_Stop(void)
{
    RoboControl_Struct.Robo_Enable = 0;

    RoboControl_Struct.Robo_Target_Vx = 0;
    RoboControl_Struct.Robo_Target_Vy = 0;
    RoboControl_Struct.Robo_Target_Wz = 0;
    //RoboControl_Struct.Shoot_State = Shoot_State_Off;
    //RoboControl_Struct.SuperCap_State = 0;
    RoboControl_Struct.Chassis_State = Chassis_OFF;
}

/*---- 重启 ----*/
void Robo_Restart(void)
{
    /*---- 重启后Pitch回到0，Yaw更新到当前位置 ----*/
    //RoboControl_Struct.Robo_Target_Yaw = INS_Data_Gimbal.YawTotalAngle;
    RoboControl_Struct.Robo_Target_Pitch = 0;
    
    
    /*---- 默认模块状态 ----*/
    RoboControl_Struct.Chassis_State = Chassis_STATIC;
    //RoboControl_Struct.Shoot_State = Shoot_State_Off;
    //RoboControl_Struct.Gimbal_State = Gimbal_State_Normal;
    RoboControl_Struct.Smooth_Start_K = 0;

    RoboControl_Struct.Robo_Enable = 1;
}
    


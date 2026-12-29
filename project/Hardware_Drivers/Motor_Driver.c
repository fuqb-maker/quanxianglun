#include "Motor_Driver.h"

/*---- 电机数据结构体 ----*/
Motor_StructTypedef Motor={0};

void Get_TotalAngle_Speed(Motor_Data_StructTypeDef *Motor_Data_Struct, float K)
{
    float Dt = DWT_GetDeltaT(&Motor_Data_Struct->Total_Angle_DWT_Count);//DT为实测秒数，可以视为时间变化量
    //差分换算转速 60代表60秒 360代表角度，计算出每分钟转速
    Motor_Data_Struct->Total_Angle_Speed_RPM = (Motor_Data_Struct->Total_Angle - Motor_Data_Struct->Total_Angle_Last) / Dt * 60.0f / 360.0f;
    //一阶低通（数学部分，暂时不理解），用于抑制差分的噪声
    Motor_Data_Struct->Total_Angle_Speed_RPM = K*Motor_Data_Struct->Total_Angle_Speed_RPM + (1-K) * Motor_Data_Struct->Total_Angle_Speed_RPM_Last;
    Motor_Data_Struct->Total_Angle_Speed_RPM_Last = Motor_Data_Struct->Total_Angle_Speed_RPM;
    
    Motor_Data_Struct->Total_Angle_Last = Motor_Data_Struct->Total_Angle;
}

#include "Motor_DAMIAO_Driver.h"

ef gh;
/*---- 达妙电机使能 ----*/
void Motor_DM_CMD_Enable(FDCAN_HandleTypeDef* hfdcan, uint16_t CAN_ID)
{
    uint8_t DM_Enable_Data[8] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFC};
    CAN_Send_Data(hfdcan, CAN_ID, DM_Enable_Data);
}

/*---- 达妙电机失能 ----*/
void Motor_DM_CMD_Disable(FDCAN_HandleTypeDef* hfdcan, uint16_t CAN_ID)
{
    uint8_t DM_Disable_Data[8] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFD};
    CAN_Send_Data(hfdcan, CAN_ID, DM_Disable_Data);
}

/*---- 达妙电机设置零点(把转子此刻的位置设为0点) ----*/
void Motor_DM_CMD_SetZero(FDCAN_HandleTypeDef* hfdcan, uint16_t CAN_ID)
{
    uint8_t DM_SetZero_Data[8] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFE};
    CAN_Send_Data(hfdcan, CAN_ID, DM_SetZero_Data);
}

/*---- 达妙电机清除错误（故障锁存 0x08~0x0E 时先清错再使能）----*/
void Motor_DM_CMD_ClearErr(FDCAN_HandleTypeDef* hfdcan, uint16_t CAN_ID)
{
    uint8_t DM_ClearErr_Data[8] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFB};
    CAN_Send_Data(hfdcan, CAN_ID, DM_ClearErr_Data);
}

/*---- 达妙电机MIT控制（_pos位置信息 _vel速度信息 _torq扭矩信息） ----*/
uint8_t DM_Send_Data[8];

void Motor_DM_CMD_MIT(FDCAN_HandleTypeDef* hfdcan, uint16_t CAN_ID, float _pos, float _vel,float _KP, float _KD, float _torq)
{
    uint16_t pos_tmp,vel_tmp,kp_tmp,kd_tmp,tor_tmp;
    
    //转化为无符号整型区间
    pos_tmp = DM_float_to_uint(_pos, P_MIN, P_MAX, 16);
    vel_tmp = DM_float_to_uint(_vel, V_MIN, V_MAX, 12);
    //kp_tmp = DM_float_to_uint(_KP, KP_MIN, KP_MAX, 12);
    //kd_tmp = DM_float_to_uint(_KD, KD_MIN, KD_MAX, 12);
    kp_tmp =_KP;
    kd_tmp =_KD;
    tor_tmp = DM_float_to_uint(_torq, T_MIN, T_MAX, 12);

    DM_Send_Data[0] = (pos_tmp >> 8);
    DM_Send_Data[1] = pos_tmp;
    DM_Send_Data[2] = (vel_tmp >> 4);
    DM_Send_Data[3] = ((vel_tmp&0xF)<<4)|(kp_tmp>>8); //&0xF用于保护数据
    DM_Send_Data[4] = kp_tmp;
    DM_Send_Data[5] = (kd_tmp >> 4);
    DM_Send_Data[6] = ((kd_tmp&0xF)<<4)|(tor_tmp>>8);
    DM_Send_Data[7] = tor_tmp;
    
    CAN_Send_Data(hfdcan, CAN_ID, DM_Send_Data);   //电机数据发送
}

/*---- 达妙电机解析反馈数据 ----*/
void Motor_DM_Analysis_Data(uint8_t *Data, Motor_Data_StructTypeDef *Motor_Data_Struct)
{
   //数据解包
   gh.Errcode = Data[0] >> 4;
   int p_int=(Data[1]<<8)|Data[2];
   int v_int=(Data[3]<<4)|(Data[4]>>4);
   int t_int=((Data[4]&0xF)<<8)|Data[5];
   int tempture=Data[6]; 

   //存放数据(码值 → 线性反解 → 工程单位)
   Motor_Data_Struct->Angle = DM_uint_to_float(p_int, P_MIN, P_MAX, 16) / 2.0f/PI * 360.0f;// (-12.5,12.5) /2π 得到“圈数”；×360 得到度
   Motor_Data_Struct->Speed_RPM = DM_uint_to_float(v_int, V_MIN, V_MAX, 12) / 2.0f/PI * 60;// (-45.0,45.0)
   Motor_Data_Struct->Torque = DM_uint_to_float(t_int, T_MIN, T_MAX, 12); //(-18.0,18.0)
   Motor_Data_Struct->Temperature = tempture;

   //得到总角度值 
   if      (Motor_Data_Struct->Angle - Motor_Data_Struct->Angle_Last >  180)    Motor_Data_Struct->Round--;
   else if (Motor_Data_Struct->Angle - Motor_Data_Struct->Angle_Last < -180)    Motor_Data_Struct->Round++;
   Motor_Data_Struct->Total_Angle = 360.0f * Motor_Data_Struct->Round + Motor_Data_Struct->Angle;
    
   //记录编码器值
   Motor_Data_Struct->Angle_Last = Motor_Data_Struct->Angle;
    
   if(gh.Errcode == 1)
   {
        Motor_Data_Struct->Ticker = 0;
        Motor_Data_Struct->If_Online = 1;
   }
}

/*---- 位置、速度和扭矩,采用线性映射的关系,将浮点型数据转换成有符号的定点数据，
其中位置采用16位数据，速度和扭矩均使用12位.
 把实数区间 [x_min, x_max] 等比例缩放成整数区间 [0, (1<<bits)−1] ----*/
int DM_float_to_uint(float x, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;                      //跨度
    float offset = x_min;
    return (int) ((x-offset)*((float)((1<<bits)-1))/span);
}

float DM_uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int)*span/((float)((1<<bits)-1)) + offset;
}
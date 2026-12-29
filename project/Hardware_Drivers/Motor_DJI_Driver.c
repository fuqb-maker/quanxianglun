#include"Motor_DJI_Driver.h"

/*---- 大疆电机发送电流函数 ----*/
void Motor_DJI_SendCurrent(FDCAN_HandleTypeDef *hfdcan, uint16_t CAN_ID, int16_t ID1_Currnet, int16_t ID2_Currnet, int16_t ID3_Currnet, int16_t ID4_Currnet)
{
    uint8_t Motor_Tx_Data[8];
	Motor_Tx_Data[0] = ID1_Currnet >> 8;
	Motor_Tx_Data[1] = ID1_Currnet & 0xFF;
    Motor_Tx_Data[2] = ID2_Currnet >> 8;
	Motor_Tx_Data[3] = ID2_Currnet & 0xFF;
    Motor_Tx_Data[4] = ID3_Currnet >> 8;
	Motor_Tx_Data[5] = ID3_Currnet & 0xFF;
    Motor_Tx_Data[6] = ID4_Currnet >> 8;
	Motor_Tx_Data[7] = ID4_Currnet & 0xFF;
    
	CAN_Send_Data(hfdcan, CAN_ID, Motor_Tx_Data);
}

/*---- 储存大疆电机参数并计算出总角度 ----*/
void Motor_DJI_Storage_Data(uint8_t *Data, Motor_Data_StructTypeDef *Motor_Data_Struct)
{
    /*===| 协议解包 |===*/
    Motor_Data_Struct->Encoder = (int16_t)(Data[0] << 8 | Data[1]);//结合数据手册食用
    Motor_Data_Struct->Speed_RPM = (int16_t)(Data[2] << 8 | Data[3]);
    Motor_Data_Struct->Torque = (int16_t)(Data[4] << 8 |Data[5]);
    Motor_Data_Struct->Temperature = (int16_t)(Data[6]);
    
    //-180~+180的角度，有实际作用
    Motor_Data_Struct->Angle = (Motor_Data_Struct->Encoder - 4096.0f) * 180.0f / 4096.0f;//结合手册理解为何这样解算
    
    /*===| 得到总角度值 |===*/
    if      (Motor_Data_Struct->Encoder - Motor_Data_Struct->Encoder_Last >  4096)    Motor_Data_Struct->Round--;
    else if (Motor_Data_Struct->Encoder - Motor_Data_Struct->Encoder_Last < -4096)    Motor_Data_Struct->Round++;
    Motor_Data_Struct->Total_Angle = 360.0f * (Motor_Data_Struct->Round + Motor_Data_Struct->Encoder / 8192.0f);
    
    /*===| 记录编码器值 |===*/
    Motor_Data_Struct->Encoder_Last = Motor_Data_Struct->Encoder;
    Motor_Data_Struct->Angle_Last = Motor_Data_Struct->Angle;
    
    Motor_Data_Struct->Ticker = 0;// 喂狗：清零"无数据计时"
    Motor_Data_Struct->If_Online = 1;  // 置位：这个电机在线
}

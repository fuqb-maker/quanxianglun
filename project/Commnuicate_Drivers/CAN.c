#include"CAN.h"
#include"Motor_DJI_Driver.h"
#include "Motor_DAMIAO_Driver.h"

uint16_t CAN3_Err_Ticker;//ErrorHandle，每1ms加1(表示有多少ms没接收到新数据，超过100就认为总线失效，重新初始化)
uint16_t CAN2_Err_Ticker;//可以理解为软件看门狗

uint8_t CAN_RX_Data1[8];
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)//接收中断
{
   FDCAN_RxHeaderTypeDef RxHeader;
   HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader, CAN_RX_Data1);
    
   if(hfdcan==&Chassis_Motor_CAN)    CAN3_Err_Ticker=0;
   else if(hfdcan==&Gimbal_Yaw_CAN)  CAN2_Err_Ticker=0; 

   uint16_t CAN_RX_ID = RxHeader.Identifier;

/*---- 底盘电机数据 ----*/ //先判断can是不是来自底盘，再判断是那个电调ID
             if (hfdcan == &Chassis_Motor_CAN   && CAN_RX_ID == Chassis_Motor1_Feedback_CAN_ID)   Motor_DJI_Storage_Data(CAN_RX_Data1, &Motor.Chassis1);
        else if (hfdcan == &Chassis_Motor_CAN   && CAN_RX_ID == Chassis_Motor2_Feedback_CAN_ID)   Motor_DJI_Storage_Data(CAN_RX_Data1, &Motor.Chassis2);
        else if (hfdcan == &Chassis_Motor_CAN   && CAN_RX_ID == Chassis_Motor3_Feedback_CAN_ID)   Motor_DJI_Storage_Data(CAN_RX_Data1, &Motor.Chassis3);
        else if (hfdcan == &Chassis_Motor_CAN   && CAN_RX_ID == Chassis_Motor4_Feedback_CAN_ID)   Motor_DJI_Storage_Data(CAN_RX_Data1, &Motor.Chassis4);

/*---- 云台电机数据 ----*/
        else if (hfdcan == &Gimbal_Yaw_CAN && CAN_RX_ID == Gimbal_Yaw_Feedback_CAN_ID)            Motor_DM_Analysis_Data(CAN_RX_Data1, &Motor.Yaw);        

}

void CAN_Send_Data(FDCAN_HandleTypeDef *hfdcan, uint16_t ID, uint8_t *TX_Data)
{
    FDCAN_TxHeaderTypeDef TxHeader;
    TxHeader.Identifier = ID;
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_8;
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_OFF;
    TxHeader.FDFormat = FDCAN_CLASSIC_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0; 
    
    //连发送数据三次（如果有失败）
    if(HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &TxHeader, TX_Data) == HAL_ERROR)
        if(HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &TxHeader, TX_Data) == HAL_ERROR)
            HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &TxHeader, TX_Data);
}

void CAN_Init(void)
{
    CAN_Filter_Init(&hfdcan1);
    CAN_Filter_Init(&hfdcan2);
    CAN_Filter_Init(&hfdcan3);
    HAL_FDCAN_Start(&hfdcan1);
    HAL_FDCAN_Start(&hfdcan2);
    HAL_FDCAN_Start(&hfdcan3);
}

void CAN_Filter_Init(FDCAN_HandleTypeDef *hfdcan) 
{
	FDCAN_FilterTypeDef sFilterConfig;

    sFilterConfig.IdType = FDCAN_STANDARD_ID;
    sFilterConfig.FilterIndex = 0;
    sFilterConfig.FilterType = FDCAN_FILTER_RANGE;
    sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    sFilterConfig.FilterID1 = 0x00;
    sFilterConfig.FilterID2 = 0x7FF;
    
    HAL_FDCAN_ConfigFilter(hfdcan, &sFilterConfig);//结构体数据写进寄存器
    HAL_FDCAN_ConfigGlobalFilter(hfdcan, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE);
    HAL_FDCAN_ActivateNotification(hfdcan, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);//打开FIFO0新消息中断
}

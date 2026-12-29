#ifndef __CAN__
#define __CAN__

#include<main.h>
#include"fdcan.h"

/*---- 底盘电机通信相关定义 ----*/
    #define Chassis_Motor_CAN                   hfdcan3    //底盘CAN
    #define Chassis_Motor_Send_CAN_ID           0x200    //底盘电机CAN发送ID
    #define Chassis_Motor1_Feedback_CAN_ID      0x201    //底盘电机1CAN反馈ID
    #define Chassis_Motor2_Feedback_CAN_ID      0x202    //底盘电机2CAN反馈ID
    #define Chassis_Motor3_Feedback_CAN_ID      0x203    //底盘电机3CAN反馈ID
    #define Chassis_Motor4_Feedback_CAN_ID      0x204    //底盘电机4CAN反馈ID

/*---- 云台yaw电机通信相关定义 ----*/
    #define Gimbal_Yaw_CAN                      hfdcan2   //Yaw_使用的CAN
    #define Gimbal_Yaw_Send_CAN_ID              0x06      //Yaw_CAN发送ID
    #define Gimbal_Yaw_Feedback_CAN_ID          0x106     //Yaw_CAN反馈ID

void CAN_Init(void);

void CAN_Send_Data(FDCAN_HandleTypeDef *hfdcan, uint16_t ID, uint8_t *TX_Data);

void CAN_Filter_Init(FDCAN_HandleTypeDef *hfdcan);

#endif

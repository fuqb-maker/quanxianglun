#ifndef __Motor_DAMIAO_Driver__
#define __Motor_DAMIAO_Driver__

#include <main.h>
/*---- 达妙相关驱动 ----*/
#define P_MIN   -3.1415926f
#define P_MAX   3.1415926f
#define V_MIN   -30  
#define V_MAX   30   
#define KP_MIN  0    
#define KP_MAX  500  
#define KD_MIN  0    
#define KD_MAX  5    
#define T_MIN   -16384    //注意量纲
#define T_MAX   16384

#define PI      3.14159f

typedef struct
{
    uint8_t Errcode;
} ef;

void Motor_DM_CMD_Enable(FDCAN_HandleTypeDef* hfdcan, uint16_t CAN_ID);
void Motor_DM_CMD_Disable(FDCAN_HandleTypeDef* hfdcan, uint16_t CAN_ID);
void Motor_DM_CMD_SetZero(FDCAN_HandleTypeDef* hfdcan, uint16_t CAN_ID);
void Motor_DM_CMD_ClearErr(FDCAN_HandleTypeDef* hfdcan, uint16_t CAN_ID);
void Motor_DM_Analysis_Data(uint8_t *Data, Motor_Data_StructTypeDef *Motor_Data_Struct);
void Motor_DM_CMD_MIT(FDCAN_HandleTypeDef* hfdcan, uint16_t CAN_ID, float _pos, float _vel,float _KP, float _KD, float _torq);
int DM_float_to_uint(float x, float x_min, float x_max, int bits);
float DM_uint_to_float(int x_int, float x_min, float x_max, int bits);

#endif

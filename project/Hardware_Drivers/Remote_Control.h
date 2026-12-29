#ifndef __Remote_Control__
#define __Remote_Control__

#include<main.h>
//缺个裁判系统

/*
1.定义 21 字节原始帧如何排布（remote_rawdata_t）；
2.定义解包后的 统一遥控状态结构体（Remote_StructTypeDef，全局变量 Remote 和快照 Remote_Last）；
3.定义 CAN 转发用的紧凑打包结构体（把摇杆和键鼠数据压到 8 字节以内）；
4.用 104 个宏把“按键是否按下、是否刚按下、是否刚松开”写成一行判断。
*/

/*---- 遥控器相关定义 ----*/
#define Remote_CH_VALUE_OFFSET      ((uint16_t)1024) //11bit摇杆范围的中值
#define Remote_Mode_C 0                              //停机
#define Remote_Mode_N 1                              //正常
#define Remote_Mode_S 2                              //键鼠

/*---- 遥控器数据结构体 ----*/
typedef struct 
{
    uint8_t If_Remote_Connect;                       //是否连接
    uint8_t If_Remote_Data_New;                      //新帧/标志位
    uint16_t Remote_GetData_Ticker;                  //断联计时

    //摇杆，归一化后为-1~+1
    float Right_X;         
    float Right_Y;
    float Left_X;
    float Left_Y;
    float Wheel; //控制侧滑轮进入不同模式

    //模式位
    uint8_t Mode;
    uint8_t Pause;
    uint8_t Custom_L;
    uint8_t Custom_R;
    uint8_t Trigger;
    
    //鼠标
    float Mouse_Vx;
    float Mouse_Vy;
    float Mouse_Vz;
    uint8_t Mouse_L;
    uint8_t Mouse_M;
    uint8_t Mouse_R;
    
    //键盘
    uint8_t Keyboard_W;
    uint8_t Keyboard_A;
    uint8_t Keyboard_S;
    uint8_t Keyboard_D;
    uint8_t Keyboard_Q;
    uint8_t Keyboard_E;
    uint8_t Keyboard_Shift;
    uint8_t Keyboard_Ctrl;
    uint8_t Keyboard_R;
    uint8_t Keyboard_F;
    uint8_t Keyboard_G;
    uint8_t Keyboard_Z;
    uint8_t Keyboard_X;
    uint8_t Keyboard_C;
    uint8_t Keyboard_V;
    uint8_t Keyboard_B;
} Remote_StructTypeDef;

//21字节原始协议帧
typedef __PACKED_STRUCT
{
    //2
    uint8_t sof_1; //帧头
    uint8_t sof_2;
    //8
    uint64_t ch_0:11; //Right_X(11表示11bit)
    uint64_t ch_1:11; //Right_Y
    uint64_t ch_2:11; //Left_Y
    uint64_t ch_3:11; //Left_X
    uint64_t mode_sw:2;
    uint64_t pause:1;
    uint64_t fn_1:1;
    uint64_t fn_2:1;
    uint64_t wheel:11;
    uint64_t trigger:1;
    //6
    int16_t mouse_x;
    int16_t mouse_y;
    int16_t mouse_z;
    //3
    uint8_t mouse_left:2;
    uint8_t mouse_right:2;
    uint8_t mouse_middle:2;
    uint8_t key1;
    uint8_t key2;
    //2
    uint16_t crc16;
}remote_rawdata_t;

//CAN转发摇杆数据（把 5 路 float 压成 int8_t 的“×100”（−100~+100，放得进 ±127），再加 1 字节位域标志（连接/模式 2bit/Pause/Custom×2/Trigger/null1）和 1 字节 null2，共 7 字节，能塞进一帧 CAN。接收端按 0.01f × x100 还原）
//*100是为了避免float值不精准吗
typedef __PACKED_STRUCT
{
    int8_t Right_X_x100;
    int8_t Right_Y_x100;
    int8_t Left_X_x100;
    int8_t Left_Y_x100;
    int8_t Wheel_x100;
    uint8_t If_Remote_Connect:1;
    uint8_t Mode:2;
    uint8_t Pause:1;
    uint8_t Custom_L:1;
    uint8_t Custom_R:1;
    uint8_t Trigger:1;
    uint8_t null1:1;
    uint8_t null2;
} Remote_CAN_Data_Joystic_TypedefStruct;

//转发键鼠数据
typedef __PACKED_STRUCT
{
    int16_t  Mouse_Vx;
    int16_t  Mouse_Vy;
    int8_t  Mouse_Vz_x100;
    uint8_t Mouse_L:1;
    uint8_t Mouse_M:1;
    uint8_t Mouse_R:1;
    uint8_t null1:5;
    uint8_t Keyboard_W:1;
    uint8_t Keyboard_A:1;
    uint8_t Keyboard_S:1;
    uint8_t Keyboard_D:1;
    uint8_t Keyboard_Q:1;
    uint8_t Keyboard_E:1;
    uint8_t Keyboard_Shift:1;
    uint8_t Keyboard_Ctrl:1;
    uint8_t Keyboard_R:1;
    uint8_t Keyboard_F:1;
    uint8_t Keyboard_G:1;
    uint8_t Keyboard_Z:1;
    uint8_t Keyboard_X:1;
    uint8_t Keyboard_C:1;
    uint8_t Keyboard_V:1;
    uint8_t Keyboard_B:1;
} Remote_CAN_Data_KeyboardMouse_TypedefStruct;

extern Remote_StructTypeDef Remote;
extern Remote_StructTypeDef Remote_Last;

void Remote_Rx_CallBack(uint8_t *DataBuff);
void Remote_Save_Last_Data(void);
void Remote_CAN_SendData_Joystic(FDCAN_HandleTypeDef *hfdcan, uint16_t CAN_ID);
void Remote_CAN_ReceiveData_Joystic(uint8_t *RxData);

#endif

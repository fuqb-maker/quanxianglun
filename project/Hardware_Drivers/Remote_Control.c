#include "Remote_Control.h"

//定义结构体
Remote_StructTypeDef Remote;
Remote_StructTypeDef Remote_Last;
remote_rawdata_t remote_rawdata;

/*---- 摇控串口中断回调函数（目前只用到摇杆） ----*/
void Remote_Rx_CallBack(uint8_t *DataBuff)    //入口：DataBuff 指向串口 DMA 收到的 21 字节原始帧
{
    //CRC16校验
    if(verify_CRC16_check_sum(DataBuff, 21) == TRUE)   // 对前 19 字节算 CRC16，与末尾 2 字节比较，通过才继续
    {
        //更新连接状态
        Remote.If_Remote_Connect = 1;
        Remote.Remote_GetData_Ticker = 0;
        Remote.If_Remote_Data_New = 1;

        //数据解包
        memcpy(&remote_rawdata, DataBuff, sizeof(remote_rawdata));
        //存储上一次数据(建议注释此处，在其他地方50ms触发一次该函数用于消抖)
//        Remote_Save_Last_Data();
        //存储数据(归一化处理)
        Remote.Right_X  = (remote_rawdata.ch_0 - Remote_CH_VALUE_OFFSET) / 660.0f; //660.0f 是实测得到的摇杆满偏幅值
        Remote.Right_Y  = (remote_rawdata.ch_1 - Remote_CH_VALUE_OFFSET) / 660.0f;
        Remote.Left_Y   = (remote_rawdata.ch_2 - Remote_CH_VALUE_OFFSET) / 660.0f;
        Remote.Left_X   = (remote_rawdata.ch_3 - Remote_CH_VALUE_OFFSET) / 660.0f;

        Remote.Mode     = remote_rawdata.mode_sw; // 模式开关 2bit：0=C 停机，1=N 正常，2=S 键鼠
        Remote.Pause    = remote_rawdata.pause;
        Remote.Custom_L = remote_rawdata.fn_1;
        Remote.Custom_R = remote_rawdata.fn_2;
        //拨轮键位(归一化)
        Remote.Wheel    = (remote_rawdata.wheel - Remote_CH_VALUE_OFFSET) / 660.0f;
        //扳机
        Remote.Trigger  = remote_rawdata.trigger;
        //鼠标
        Remote.Mouse_Vx = (remote_rawdata.mouse_x) / 32.0f;
        Remote.Mouse_Vy = (remote_rawdata.mouse_y) / 32.0f;
        Remote.Mouse_Vz = (remote_rawdata.mouse_z) / 32.0f;
        
        Remote.Mouse_L = remote_rawdata.mouse_left;
        Remote.Mouse_M = remote_rawdata.mouse_middle;
        Remote.Mouse_R = remote_rawdata.mouse_right;
        //键盘
        Remote.Keyboard_W       = !!(remote_rawdata.key1 & 0x01);
        Remote.Keyboard_S       = !!(remote_rawdata.key1 & 0x02);
        Remote.Keyboard_A       = !!(remote_rawdata.key1 & 0x04);
        Remote.Keyboard_D       = !!(remote_rawdata.key1 & 0x08);
        Remote.Keyboard_Shift   = !!(remote_rawdata.key1 & 0x10);
        Remote.Keyboard_Ctrl    = !!(remote_rawdata.key1 & 0x20);
        Remote.Keyboard_Q       = !!(remote_rawdata.key1 & 0x40);
        Remote.Keyboard_E       = !!(remote_rawdata.key1 & 0x80);
        Remote.Keyboard_R       = !!(remote_rawdata.key2 & 0x01);
        Remote.Keyboard_F       = !!(remote_rawdata.key2 & 0x02);
        Remote.Keyboard_G       = !!(remote_rawdata.key2 & 0x04);
        Remote.Keyboard_Z       = !!(remote_rawdata.key2 & 0x08);
        Remote.Keyboard_X       = !!(remote_rawdata.key2 & 0x10);
        Remote.Keyboard_C       = !!(remote_rawdata.key2 & 0x20);
        Remote.Keyboard_V       = !!(remote_rawdata.key2 & 0x40);
        Remote.Keyboard_B       = !!(remote_rawdata.key2 & 0x80);
    }
}

/*---- 记录上一次值，用于消抖(建议50ms以上触发一次) ----*/
void Remote_Save_Last_Data(void)                      // 快照函数：把当前 Remote 整份拷到 Remote_Last（按键沿检测用）
{
    Remote_Last.If_Remote_Data_New = 1;               // 置握手标志：告诉主任务“快照已就位，等你消费”
    while(Remote_Last.If_Remote_Data_New == 1) osDelay(1);
    memcpy(&Remote_Last, &Remote, sizeof(Remote_StructTypeDef));
}

/*---- CAN发送摇杆数据 ----*/
void Remote_CAN_SendData_Joystic(FDCAN_HandleTypeDef *hfdcan, uint16_t CAN_ID)
{
    Remote_CAN_Data_Joystic_TypedefStruct Joystick;
    
    Joystick.If_Remote_Connect  = Remote.If_Remote_Connect ;
    
    //限幅
    Limit_float(&Remote.Right_X, 1, -1);              // 把摇杆量钳到 [-1, +1]，防止 ×100 后超出 int8 范围（±127）
    Limit_float(&Remote.Right_Y, 1, -1);
    Limit_float(&Remote.Left_X, 1, -1);
    Limit_float(&Remote.Left_Y, 1, -1);
    Limit_float(&Remote.Wheel, 1, -1);
    
    Joystick.Right_X_x100       = 100*Remote.Right_X       ;       //接收端 ÷100 还原
    Joystick.Right_Y_x100       = 100*Remote.Right_Y       ;
    Joystick.Left_X_x100        = 100*Remote.Left_X        ;
    Joystick.Left_Y_x100        = 100*Remote.Left_Y        ;
    Joystick.Wheel_x100         = 100*Remote.Wheel         ;
    Joystick.If_Remote_Connect  = Remote.If_Remote_Connect ;
    Joystick.Mode               = Remote.Mode              ;
    Joystick.Pause              = Remote.Pause             ;
    Joystick.Custom_L           = Remote.Custom_L          ;
    Joystick.Custom_R           = Remote.Custom_R          ;
    Joystick.Trigger            = Remote.Trigger           ;
    
    CAN_Send_Data(hfdcan, CAN_ID, (uint8_t *)&Joystick);
}

/*---- CAN接收摇杆数据 ----*/
void Remote_CAN_ReceiveData_Joystic(uint8_t *RxData)
{
    Remote_CAN_Data_Joystic_TypedefStruct Joystick;
    memcpy(&Joystick, RxData, sizeof(Remote_CAN_Data_Joystic_TypedefStruct));    
    
    Remote.If_Remote_Connect  = Joystick.If_Remote_Connect    ;
        
    Remote.Right_X            = 0.01f * Joystick.Right_X_x100 ;
    Remote.Right_Y            = 0.01f * Joystick.Right_Y_x100 ;
    Remote.Left_X             = 0.01f * Joystick.Left_X_x100  ;
    Remote.Left_Y             = 0.01f * Joystick.Left_Y_x100  ;
    Remote.Wheel              = 0.01f * Joystick.Wheel_x100   ;
    Remote.If_Remote_Connect  = Joystick.If_Remote_Connect    ;
    Remote.Mode               = Joystick.Mode                 ;
    Remote.Pause              = Joystick.Pause                ;
    Remote.Custom_L           = Joystick.Custom_L             ;
    Remote.Custom_R           = Joystick.Custom_R             ;
    Remote.Trigger            = Joystick.Trigger              ;
    
    //更新连接状态
    Remote.If_Remote_Connect = 1;
    Remote.Remote_GetData_Ticker = 0;
    Remote.If_Remote_Data_New = 1;
}

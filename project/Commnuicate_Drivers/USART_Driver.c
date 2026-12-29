#include "USART_Driver.h"
#include "Remote_Control.h"
#include "IBUS_Driver.h"

uint8_t UART4_RX_Data[256]      = {0}; //遥控
uint8_t UART5_RX_Data[256]      = {0}; //裁判

/*---- 极简解包：只认遥控 21 字节帧 ----*/
static void Remote_Frame_Unpack(uint8_t *frame)  
{
    if (frame[0] == 0xA9 && frame[1] == 0x53)    // 帧头 0xA9 0x53
        Remote_Rx_CallBack(frame);               // CRC 校验、更新 Remote 都在里面
}

/*---- USART接收空闲事件回调函数 ----*/
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if(huart == &huart4)
    {
        IBUS_Data_Unpack(UART4_RX_Data,Size);
        //if(Size >= 21) Remote_Frame_Unpack(UART4_RX_Data);
        
		HAL_UARTEx_ReceiveToIdle_DMA(&huart4, UART4_RX_Data, 256);
        __HAL_DMA_DISABLE_IT(huart4.hdmarx, DMA_IT_HT);
    }
}

/*---- 串口初始化 ----*/
void USART_Init(void)
{
    IBUS_Init();
    HAL_UARTEx_ReceiveToIdle_DMA(&huart4, UART4_RX_Data, 256);
    HAL_UARTEx_ReceiveToIdle_DMA(&huart5, UART5_RX_Data, 256);

    //关闭DMA半传输中断
    __HAL_DMA_DISABLE_IT(huart4.hdmarx, DMA_IT_HT);
    __HAL_DMA_DISABLE_IT(huart5.hdmarx, DMA_IT_HT);
}

/*---- 串口错误恢复 ----*/
void HAL_UART_ErrorCallback(UART_HandleTypeDef * huart)
{
    if(huart == &huart4)
    {
		HAL_UARTEx_ReceiveToIdle_DMA(&huart4, UART4_RX_Data, 256);
        __HAL_DMA_DISABLE_IT(huart4.hdmarx, DMA_IT_HT);
    }
}

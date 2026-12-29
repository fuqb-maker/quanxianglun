/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : app_freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
osThreadId defaultTaskHandle;
osThreadId RoboHandle;
osThreadId ChassisHandle;
osThreadId CommunicateHandle;
osThreadId ErrorHandleHandle;
osThreadId INSHandle;
osThreadId GimbalHandle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void const * argument);
void Robo_Task(void const * argument);
void Chassis_Task(void const * argument);
void Communicate_Task(void const * argument);
void ErrorHandle_Task(void const * argument);
void INS_Task(void const * argument);
void Gimbal_Task(void const * argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* definition and creation of defaultTask */
  osThreadDef(defaultTask, StartDefaultTask, osPriorityNormal, 0, 128);
  defaultTaskHandle = osThreadCreate(osThread(defaultTask), NULL);

  /* definition and creation of Robo */
  osThreadDef(Robo, Robo_Task, osPriorityIdle, 0, 512);
  RoboHandle = osThreadCreate(osThread(Robo), NULL);

  /* definition and creation of Chassis */
  osThreadDef(Chassis, Chassis_Task, osPriorityIdle, 0, 1024);
  ChassisHandle = osThreadCreate(osThread(Chassis), NULL);

  /* definition and creation of Communicate */
  osThreadDef(Communicate, Communicate_Task, osPriorityIdle, 0, 512);
  CommunicateHandle = osThreadCreate(osThread(Communicate), NULL);

  /* definition and creation of ErrorHandle */
  osThreadDef(ErrorHandle, ErrorHandle_Task, osPriorityIdle, 0, 256);
  ErrorHandleHandle = osThreadCreate(osThread(ErrorHandle), NULL);

  /* definition and creation of INS */
  osThreadDef(INS, INS_Task, osPriorityIdle, 0, 1024);
  INSHandle = osThreadCreate(osThread(INS), NULL);

  /* definition and creation of Gimbal */
  osThreadDef(Gimbal, Gimbal_Task, osPriorityIdle, 0, 1024);
  GimbalHandle = osThreadCreate(osThread(Gimbal), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
#include "Robot_Control.h"
#include "Remote_Control.h"
#include "Motor_Driver.h"
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void const * argument)
{
  /* USER CODE BEGIN StartDefaultTask */
  /* Infinite loop */
  //uint8_t time_number=0;
  for(;;)
  {
    /*---- 电机角度计算速度 ----*/
    Get_TotalAngle_Speed(&Motor.Pitch, 0.3f);
    //time_number++;
		   /*
				if(time_number>2)
        {
          Remote_Save_Last_Data();
          time_number=0;
        }
        */
        osDelay(5);
    
  }
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_Robo_Task */
/**
* @brief Function implementing the Robo thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Robo_Task */
__weak void Robo_Task(void const * argument)
{
  /* USER CODE BEGIN Robo_Task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END Robo_Task */
}

/* USER CODE BEGIN Header_Chassis_Task */
/**
* @brief Function implementing the Chassis thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Chassis_Task */
__weak void Chassis_Task(void const * argument)
{
  /* USER CODE BEGIN Chassis_Task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END Chassis_Task */
}

/* USER CODE BEGIN Header_Communicate_Task */
/**
* @brief Function implementing the Communicate thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Communicate_Task */
__weak void Communicate_Task(void const * argument)
{
  /* USER CODE BEGIN Communicate_Task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END Communicate_Task */
}

/* USER CODE BEGIN Header_ErrorHandle_Task */
/**
* @brief Function implementing the ErrorHandle thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_ErrorHandle_Task */
__weak void ErrorHandle_Task(void const * argument)
{
  /* USER CODE BEGIN ErrorHandle_Task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END ErrorHandle_Task */
}

/* USER CODE BEGIN Header_INS_Task */
/**
* @brief Function implementing the INS thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_INS_Task */
__weak void INS_Task(void const * argument)
{
  /* USER CODE BEGIN INS_Task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END INS_Task */
}

/* USER CODE BEGIN Header_Gimbal_Task */
/**
* @brief Function implementing the Gimbal thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Gimbal_Task */
__weak void Gimbal_Task(void const * argument)
{
  /* USER CODE BEGIN Gimbal_Task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END Gimbal_Task */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */


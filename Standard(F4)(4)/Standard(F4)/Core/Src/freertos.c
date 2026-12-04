/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include "stdio.h"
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
/* Definitions for ChassisTask */
osThreadId_t ChassisTaskHandle;
const osThreadAttr_t ChassisTask_attributes = {
  .name = "ChassisTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityRealtime,
};
/* Definitions for UartRecvTask */
osThreadId_t UartRecvTaskHandle;
const osThreadAttr_t UartRecvTask_attributes = {
  .name = "UartRecvTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for GimbalTask */
osThreadId_t GimbalTaskHandle;
const osThreadAttr_t GimbalTask_attributes = {
  .name = "GimbalTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for HipnucTask */
osThreadId_t HipnucTaskHandle;
const osThreadAttr_t HipnucTask_attributes = {
  .name = "HipnucTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for JudgSysTask */
osThreadId_t JudgSysTaskHandle;
const osThreadAttr_t JudgSysTask_attributes = {
  .name = "JudgSysTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for VTMTask */
osThreadId_t VTMTaskHandle;
const osThreadAttr_t VTMTask_attributes = {
  .name = "VTMTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for ChassisInfo */
osEventFlagsId_t ChassisInfoHandle;
const osEventFlagsAttr_t ChassisInfo_attributes = {
  .name = "ChassisInfo"
};
/* Definitions for VTMEvent */
osEventFlagsId_t VTMEventHandle;
const osEventFlagsAttr_t VTMEvent_attributes = {
  .name = "VTMEvent"
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartChassisTask(void *argument);
void StartUartRecvTask(void *argument);
void StartGimbalTask(void *argument);
void StartHipnucTask(void *argument);
void StartJudgSysTask(void *argument);
void StartVTMTask(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* Hook prototypes */
void vApplicationStackOverflowHook(xTaskHandle xTask, signed char *pcTaskName);

/* USER CODE BEGIN 4 */
void vApplicationStackOverflowHook(xTaskHandle xTask, signed char *pcTaskName)
{
	for(;;)
	{
		printf("%c\n",*pcTaskName);
		vTaskDelay(pdMS_TO_TICKS(1000));
	}
   /* Run time stack overflow checking is performed if
   configCHECK_FOR_STACK_OVERFLOW is defined to 1 or 2. This hook function is
   called if a stack overflow is detected. */
}
/* USER CODE END 4 */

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
  /* creation of ChassisTask */
  ChassisTaskHandle = osThreadNew(StartChassisTask, NULL, &ChassisTask_attributes);

  /* creation of UartRecvTask */
  UartRecvTaskHandle = osThreadNew(StartUartRecvTask, NULL, &UartRecvTask_attributes);

  /* creation of GimbalTask */
  GimbalTaskHandle = osThreadNew(StartGimbalTask, NULL, &GimbalTask_attributes);

  /* creation of HipnucTask */
  HipnucTaskHandle = osThreadNew(StartHipnucTask, NULL, &HipnucTask_attributes);

  /* creation of JudgSysTask */
  JudgSysTaskHandle = osThreadNew(StartJudgSysTask, NULL, &JudgSysTask_attributes);

  /* creation of VTMTask */
  VTMTaskHandle = osThreadNew(StartVTMTask, NULL, &VTMTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* Create the event(s) */
  /* creation of ChassisInfo */
  ChassisInfoHandle = osEventFlagsNew(&ChassisInfo_attributes);

  /* creation of VTMEvent */
  VTMEventHandle = osEventFlagsNew(&VTMEvent_attributes);

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartChassisTask */
/**
  * @brief  Function implementing the ChassisTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartChassisTask */
__weak void StartChassisTask(void *argument)
{
  /* USER CODE BEGIN StartChassisTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartChassisTask */
}

/* USER CODE BEGIN Header_StartUartRecvTask */
/**
* @brief Function implementing the UartRecvTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartUartRecvTask */
__weak void StartUartRecvTask(void *argument)
{
  /* USER CODE BEGIN StartUartRecvTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartUartRecvTask */
}

/* USER CODE BEGIN Header_StartGimbalTask */
/**
* @brief Function implementing the GimbalTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartGimbalTask */
__weak void StartGimbalTask(void *argument)
{
  /* USER CODE BEGIN StartGimbalTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartGimbalTask */
}

/* USER CODE BEGIN Header_StartHipnucTask */
/**
* @brief Function implementing the HipnucTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartHipnucTask */
__weak void StartHipnucTask(void *argument)
{
  /* USER CODE BEGIN StartHipnucTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartHipnucTask */
}

/* USER CODE BEGIN Header_StartJudgSysTask */
/**
* @brief Function implementing the JudgSysTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartJudgSysTask */
__weak void StartJudgSysTask(void *argument)
{
  /* USER CODE BEGIN StartJudgSysTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartJudgSysTask */
}

/* USER CODE BEGIN Header_StartVTMTask */
/**
* @brief Function implementing the VTMTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartVTMTask */
__weak void StartVTMTask(void *argument)
{
  /* USER CODE BEGIN StartVTMTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartVTMTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */


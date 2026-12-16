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
/* Definitions for LaunchTask */
osThreadId_t LaunchTaskHandle;
const osThreadAttr_t LaunchTask_attributes = {
  .name = "LaunchTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for UartRecvTask */
osThreadId_t UartRecvTaskHandle;
const osThreadAttr_t UartRecvTask_attributes = {
  .name = "UartRecvTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for PitchTask */
osThreadId_t PitchTaskHandle;
const osThreadAttr_t PitchTask_attributes = {
  .name = "PitchTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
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

void StartLaunchTask(void *argument);
void StartUartRecvTask(void *argument);
void StartPitchTask(void *argument);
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
  /* creation of LaunchTask */
  LaunchTaskHandle = osThreadNew(StartLaunchTask, NULL, &LaunchTask_attributes);

  /* creation of UartRecvTask */
  UartRecvTaskHandle = osThreadNew(StartUartRecvTask, NULL, &UartRecvTask_attributes);

  /* creation of PitchTask */
  PitchTaskHandle = osThreadNew(StartPitchTask, NULL, &PitchTask_attributes);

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
//    while(BMI088_init())
//    {
//        ;
//    }
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartLaunchTask */
/**
  * @brief  Function implementing the LaunchTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartLaunchTask */
__weak void StartLaunchTask(void *argument)
{
  /* USER CODE BEGIN StartLaunchTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartLaunchTask */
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

/* USER CODE BEGIN Header_StartPitchTask */
/**
* @brief Function implementing the PitchTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartPitchTask */
__weak void StartPitchTask(void *argument)
{
  /* USER CODE BEGIN StartPitchTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartPitchTask */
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


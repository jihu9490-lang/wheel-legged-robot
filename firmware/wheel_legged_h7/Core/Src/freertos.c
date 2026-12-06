/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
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
#include "FreeRTOS.h"
#include "cmsis_os2.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "robot_shared.h"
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
/* Definitions for Telemetry_Task */
osThreadId_t Telemetry_TaskHandle;
const osThreadAttr_t Telemetry_Task_attributes = {
  .name = "Telemetry_Task",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for INS_Task */
osThreadId_t INS_TaskHandle;
const osThreadAttr_t INS_Task_attributes = {
  .name = "INS_Task",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityRealtime,
};
/* Definitions for RobotCtrl_Task */
osThreadId_t RobotCtrl_TaskHandle;
const osThreadAttr_t RobotCtrl_Task_attributes = {
  .name = "RobotCtrl_Task",
  .stack_size = 1536 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for Safety_Cmd_Task */
osThreadId_t Safety_Cmd_TaskHandle;
const osThreadAttr_t Safety_Cmd_Task_attributes = {
  .name = "Safety_Cmd_Task",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for UI_Buzzer_Task */
osThreadId_t UI_Buzzer_TaskHandle;
const osThreadAttr_t UI_Buzzer_Task_attributes = {
  .name = "UI_Buzzer_Task",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityLow,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void Telemetry_Task_Entry(void *argument);
void INS_Task_Entry(void *argument);
void RobotCtrl_Task_Entry(void *argument);
void Safety_Cmd_Task_Entry(void *argument);
void UI_Buzzer_Task_Entry(void *argument);

extern void MX_USB_DEVICE_Init(void);
void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* Hook prototypes */
void vApplicationStackOverflowHook(xTaskHandle xTask, char *pcTaskName);
void vApplicationMallocFailedHook(void);

/* USER CODE BEGIN 4 */
void vApplicationStackOverflowHook(xTaskHandle xTask, char *pcTaskName)
{
   /* Run time stack overflow checking is performed if
   configCHECK_FOR_STACK_OVERFLOW is defined to 1 or 2. This hook function is
   called if a stack overflow is detected. */
   (void)xTask;
   (void)pcTaskName;
   shared_set_fault_bit(FAULT_STACK_OR_MALLOC);
   robot_emergency_stop_now();
   taskDISABLE_INTERRUPTS();
   for (;;) {
   }
}
/* USER CODE END 4 */

/* USER CODE BEGIN 5 */
void vApplicationMallocFailedHook(void)
{
   /* vApplicationMallocFailedHook() will only be called if
   configUSE_MALLOC_FAILED_HOOK is set to 1 in FreeRTOSConfig.h. It is a hook
   function that will get called if a call to pvPortMalloc() fails.
   pvPortMalloc() is called internally by the kernel whenever a task, queue,
   timer or semaphore is created. It is also called by various parts of the
   demo application. If heap_1.c or heap_2.c are used, then the size of the
   heap available to pvPortMalloc() is defined by configTOTAL_HEAP_SIZE in
   FreeRTOSConfig.h, and the xPortGetFreeHeapSize() API function can be used
   to query the size of free heap space that remains (although it does not
   provide information on how the remaining heap might be fragmented). */
   shared_set_fault_bit(FAULT_STACK_OR_MALLOC);
   robot_emergency_stop_now();
   taskDISABLE_INTERRUPTS();
   for (;;) {
   }
}
/* USER CODE END 5 */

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
  /* creation of Telemetry_Task */
  Telemetry_TaskHandle = osThreadNew(Telemetry_Task_Entry, NULL, &Telemetry_Task_attributes);

  /* creation of INS_Task */
  INS_TaskHandle = osThreadNew(INS_Task_Entry, NULL, &INS_Task_attributes);

  /* creation of RobotCtrl_Task */
  RobotCtrl_TaskHandle = osThreadNew(RobotCtrl_Task_Entry, NULL, &RobotCtrl_Task_attributes);

  /* creation of Safety_Cmd_Task */
  Safety_Cmd_TaskHandle = osThreadNew(Safety_Cmd_Task_Entry, NULL, &Safety_Cmd_Task_attributes);

  /* creation of UI_Buzzer_Task */
  UI_Buzzer_TaskHandle = osThreadNew(UI_Buzzer_Task_Entry, NULL, &UI_Buzzer_Task_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_Telemetry_Task_Entry */
/**
  * @brief  Function implementing the Telemetry_Task thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_Telemetry_Task_Entry */
__weak void Telemetry_Task_Entry(void *argument)
{
  /* init code for USB_DEVICE */
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN Telemetry_Task_Entry */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END Telemetry_Task_Entry */
}

/* USER CODE BEGIN Header_INS_Task_Entry */
/**
* @brief Function implementing the INS_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_INS_Task_Entry */
__weak void INS_Task_Entry(void *argument)
{
  /* USER CODE BEGIN INS_Task_Entry */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END INS_Task_Entry */
}

/* USER CODE BEGIN Header_RobotCtrl_Task_Entry */
/**
* @brief Function implementing the RobotCtrl_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_RobotCtrl_Task_Entry */
__weak void RobotCtrl_Task_Entry(void *argument)
{
  /* USER CODE BEGIN RobotCtrl_Task_Entry */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END RobotCtrl_Task_Entry */
}

/* USER CODE BEGIN Header_Safety_Cmd_Task_Entry */
/**
* @brief Function implementing the Safety_Cmd_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Safety_Cmd_Task_Entry */
__weak void Safety_Cmd_Task_Entry(void *argument)
{
  /* USER CODE BEGIN Safety_Cmd_Task_Entry */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END Safety_Cmd_Task_Entry */
}

/* USER CODE BEGIN Header_UI_Buzzer_Task_Entry */
/**
* @brief Function implementing the UI_Buzzer_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_UI_Buzzer_Task_Entry */
__weak void UI_Buzzer_Task_Entry(void *argument)
{
  /* USER CODE BEGIN UI_Buzzer_Task_Entry */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END UI_Buzzer_Task_Entry */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */


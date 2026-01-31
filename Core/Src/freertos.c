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
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "app_control.h"
#include "mpu6050.h"
#include "global.h"
#include <stdio.h> // Cho sprintf
#include "string.h"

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
osThreadId ControlTaskHandle;
osThreadId TelemetryTaskHandle;
osThreadId HealthTaskHandle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartControlTask(void const * argument);
void StartTelemetryTask(void const * argument);
void StartHealthTask(void const * argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* GetIdleTaskMemory prototype (linked to static allocation support) */
void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize );

/* USER CODE BEGIN GET_IDLE_TASK_MEMORY */
static StaticTask_t xIdleTaskTCBBuffer;
static StackType_t xIdleStack[configMINIMAL_STACK_SIZE];

void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize )
{
  *ppxIdleTaskTCBBuffer = &xIdleTaskTCBBuffer;
  *ppxIdleTaskStackBuffer = &xIdleStack[0];
  *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
  /* place for user code */
}
/* USER CODE END GET_IDLE_TASK_MEMORY */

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
  /* definition and creation of ControlTask */
  osThreadDef(ControlTask, StartControlTask, osPriorityRealtime, 0, 512);
  ControlTaskHandle = osThreadCreate(osThread(ControlTask), NULL);

  /* definition and creation of TelemetryTask */
  osThreadDef(TelemetryTask, StartTelemetryTask, osPriorityNormal, 0, 512);
  TelemetryTaskHandle = osThreadCreate(osThread(TelemetryTask), NULL);

  /* definition and creation of HealthTask */
  osThreadDef(HealthTask, StartHealthTask, osPriorityLow, 0, 128);
  HealthTaskHandle = osThreadCreate(osThread(HealthTask), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

}

/* USER CODE BEGIN Header_StartControlTask */
/**
  * @brief  Function implementing the controlTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartControlTask */
void StartControlTask(void const * argument)
{
  /* USER CODE BEGIN StartControlTask */
  
  // 1. Kích hoạt hệ thống & Load PID (QUAN TRỌNG)
  App_Control_Init(); 

  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xFrequency = pdMS_TO_TICKS(10); // Chu kỳ 10ms

  for(;;)
  {
      // --- JOB: Chạy vòng lặp điều khiển ---
      // Lưu ý: Trong hàm này đã bao gồm MPU6050_Read và Servo_Set rồi
      App_Control_Loop(); 

      // Đảm bảo chạy đúng chu kỳ 10ms (Real-time)
      vTaskDelayUntil(&xLastWakeTime, xFrequency);
  }
  /* USER CODE END StartControlTask */
}

/* USER CODE BEGIN Header_StartTelemetryTask */
/**
* @brief Function implementing the TelemetryTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTelemetryTask */
void StartTelemetryTask(void const * argument)
{
  /* USER CODE BEGIN StartTelemetryTask */
  
  char msg_buffer[128]; // Buffer để chứa chuỗi in ra

  for(;;)
  {
      // Format compatible with Arduino Serial Plotter & Python Script
      // Min:0,Max:320,BallX:160,BallY:120,TargX:160,TargY:120
      // We send Min/Max to force the plotter scale to be fixed.
      int len = sprintf(msg_buffer, "Min:0,Max:320,BallX:%.1f,BallY:%.1f,TargX:%.1f,TargY:%.1f\r\n", 
              g_sysState.ball_x_meas,
              g_sysState.ball_y_meas,
              // Note: We need to access target_x/y used in app_control. 
              // Since they are local variables in app_control, we might need to expose them in global.h
              // For now, we can calculate them back or just use the PID Setpoint if available.
              // Actually, PID Setpoint is 'roll_target' (Angle), not X coordinate. 
              // So plotting TargetX is hard without exposing it.
              // Let's just plot BallX/BallY first.
              (float)CENTER_X, (float)CENTER_Y // Placeholder for Target
              );
      
      // Better approach: Expose Target in global.h or just accept Ball Meas for now.
      // Let's re-read values from global structs if possible, or just plot Ball.
      len = sprintf(msg_buffer, "Min:0,Max:320,BallX:%.1f,BallY:%.1f\r\n", 
            g_sysState.ball_x_meas, g_sysState.ball_y_meas);

      // Gửi qua UART1 (USB to Serial) để đại ca xem trên máy tính
      HAL_UART_Transmit(&huart1, (uint8_t*)msg_buffer, len, 10);

      // Gửi 20 lần/giây (50ms) là đủ nhìn, không cần nhanh quá
      osDelay(50);
  }
  /* USER CODE END StartTelemetryTask */
}

/* USER CODE BEGIN Header_StartHealthTask */
/**
* @brief Function implementing the HealthTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartHealthTask */
void StartHealthTask(void const * argument)
{
  /* USER CODE BEGIN StartHealthTask */
  /* Task Health: Chạy 100ms - Blinky LED & Watchdog */
    for(;;) {
        // --- JOB T6: System Health ---
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13); // Nháy LED báo sống
        // HAL_IWDG_Refresh(&hiwdg); // Reset Watchdog nếu có
        osDelay(100);
    }
  /* USER CODE END StartHealthTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

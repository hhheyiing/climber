/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under BSD 3-Clause license,
  * the "License"; You may not use this file except in compliance with the
  * License. You may obtain a copy of the License at:
  *                        opensource.org/licenses/BSD-3-Clause
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "dma.h"
#include "iwdg.h"
#include "tim.h"
#include "usart.h" 
#include "gpio.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include "all.h"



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

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
char cmd[MAX_COMMAND];
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_TIM1_Init();
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  MX_TIM14_Init();
  MX_ADC1_Init();
  MX_IWDG_Init();
  /* USER CODE BEGIN 2 */
  HAL_IWDG_Refresh(&hiwdg);
    TIM1_Init();
    TIM3_Init();
    HAL_TIM_Base_Start(&htim14);
    HAL_TIM_Base_Start_IT(&htim14);
    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
    Mechanical_Brake_unlock();
    ADC_init();
    GPIO_InitTypeDef GPIO_InitStruct = {0};
     GPIO_InitStruct.Pin = GPIO_PIN_4|GPIO_PIN_5;
    GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
    GPIO_InitStruct.Pull = GPIO_PULLDOWN;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
    HAL_IWDG_Refresh(&hiwdg);



printf("System started\r\n");

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
      //HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
//      HAL_GPIO_WritePin(LED_GPIO_Port,LED_Pin,GPIO_PIN_RESET);
//      HAL_Delay(1000);
//      HAL_GPIO_WritePin(LED_GPIO_Port,LED_Pin,GPIO_PIN_SET);
//      HAL_Delay(1000);
//      printf("on");

    //printf("cmd");
__HAL_UART_ENABLE_IT(&huart1, UART_IT_ERR);
HAL_IWDG_Refresh(&hiwdg);
Fault_Report_main();


       //printf("ProcessCommand_ready = %d\r\n", ProcessCommand_ready);
//       HAL_Delay(1000);
    if(ProcessCommand_ready)
    {   
        static uint32_t last_rx_time = 0;
         __disable_irq(); // 临界区
            uint16_t len = rx_index;
            
            memcpy(cmd, rx_buffer, len);
            cmd[len] = '\0'; // 确保终止
            __enable_irq();
            //printf("cmd=%s\r\n",cmd);
            ProcessCommand(cmd); // 处理命令
            
            // 唯一重置点
            __disable_irq();
            rx_index = 0;
            ProcessCommand_ready = 0;
            __enable_irq();
        
//        strcpy(rx_buffer_main, rx_buffer);
//        rx_buffer_main[MAX_COMMAND-1] = '\0';
        last_command_time = HAL_GetTick(); // ��������յ�ָ���ʱ��
        //printf("Received: %s\r\n", rx_buffer_main);
        //ProcessCommand(rx_buffer_main);
        serial_control_active = 1U;
        last_rx_time = HAL_GetTick(); // 更新活动时间
        
        
         if((HAL_GetTick() - last_rx_time) > 3000) {
            __HAL_UART_DISABLE_IT(&huart1, UART_IT_RXNE | UART_IT_ERR);
            HAL_UART_AbortReceive(&huart1);
             __HAL_UART_CLEAR_FLAG(&huart1, 
            UART_CLEAR_OREF |   // 溢出错误
            UART_CLEAR_NEF  |   // 噪声错误
            UART_CLEAR_FEF  |   // 帧错误
            UART_CLEAR_PEF);    // 奇偶错误
        
        // 2. 强制重置接收状态
        huart1.RxState = HAL_UART_STATE_READY;
        huart1.RxXferCount = 1;
        //rx_index = 0; // 重置缓冲区
        // 3. 立即重启接收（关键！）
        
            HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
            last_rx_time = HAL_GetTick();
        }
        
    }
    int oi;
    oi++;
    if(oi%10==0)
    //printf("cmd=%s\r\n",cmd);
    
     if (serial_control_active &&
         ((HAL_GetTick() - last_command_time) > SERIAL_CONTROL_TIMEOUT_MS))
    {
        serial_control_active = 0U;
        if (!fault_latched && !emergencystatus)
        {
            serial_stop_latched = 0U;
            SetPower_target(0);
        }
    }
    
    
    //button_main();
    
    if(emergencystatus==1)
    {
        SetPower_target(0);
        
        if(abs(pwm_current)<5)
        {
            Mechanical_Brake_lockup();
            SetPower_target(0);
        }
         
    }
    button_main();
    auto_stop_atzerospeed();
    charge_at_lockup();
    Get_current_and_protect();
    
    HAL_IWDG_Refresh(&hiwdg);
    ChangePWM_main();
    
//    Set_Tim1_Ch1_G4_DutyPercent(0);
//    Set_Tim3_Ch2_G1_DutyPercent(0);
//    
//    Set_Tim3_Ch1_G3_DutyPercent(0);
//    Set_Tim1_Ch4_G2_DutyPercent(0);
//    HAL_IWDG_Refresh(&hiwdg);
//    HAL_Delay(1000);
//        HAL_IWDG_Refresh(&hiwdg);
//    HAL_Delay(1000);
//    
//    Set_Tim1_Ch1_G4_DutyPercent(0);
//    Set_Tim3_Ch2_G1_DutyPercent(50);
//    
//    Set_Tim3_Ch1_G3_DutyPercent(50);
//    Set_Tim1_Ch4_G2_DutyPercent(0);
//    
//    
//    
//    HAL_IWDG_Refresh(&hiwdg);
//    HAL_Delay(1000);
//        HAL_IWDG_Refresh(&hiwdg);
//    HAL_Delay(1000);
//    HAL_IWDG_Refresh(&hiwdg);
//   
//    Set_Tim1_Ch1_G4_DutyPercent(0);
//    Set_Tim3_Ch2_G1_DutyPercent(0);
//    
//    Set_Tim3_Ch1_G3_DutyPercent(0);
//    Set_Tim1_Ch4_G2_DutyPercent(0);
   
   
   
//   
//    HAL_Delay(1000);
//        HAL_IWDG_Refresh(&hiwdg);
//    HAL_Delay(1000);
    
    
    
    //void Set_Tim1_Ch1_G4_DutyPercent(uint8_t percent);//低电平打开mos


///void Set_Tim1_Ch4_G2_DutyPercent(uint8_t percent);//高电平打开mos

//void Set_Tim3_Ch1_G3_DutyPercent(uint8_t percent);//低电平打开mos

//void Set_Tim3_Ch2_G1_DutyPercent(uint8_t percent);//高电平打开mos

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);
  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_LSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSIDiv = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
  /** Initializes the peripherals clocks
  */
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART1|RCC_PERIPHCLK_ADC;
  PeriphClkInit.Usart1ClockSelection = RCC_USART1CLKSOURCE_PCLK1;
  PeriphClkInit.AdcClockSelection = RCC_ADCCLKSOURCE_SYSCLK;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/

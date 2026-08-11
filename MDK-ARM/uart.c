#include "all.h"
volatile int ProcessCommand_ready;
volatile uint8_t serial_stop_latched=0;
volatile uint8_t serial_control_active=0U;
char motor_type_s[50];
int motor_speed_int;
int emergencystatus=0;  
HAL_StatusTypeDef return_state;
volatile uint32_t last_command_time = 0; // 最后一次收到指令的时间（ms）
//void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
//{
//    if (huart == &huart1)
//    {
//        if (rx_byte == '\n' || rx_byte == '\r')
//        {
//            if (rx_index > 0)
//            {
//                rx_buffer[rx_index] = '\0';  // 字符串结束
//                //strcpy(rx_buffer_main, rx_buffer);
//                ProcessCommand_ready = 1;   // 处理指令
//                //rx_index = 0;                // 重置缓冲区索引
//                
//            }
//            
//        }
//        
//        else 
//        {
//            
//        if (rx_index < MAX_COMMAND - 1)
//        {
//            rx_buffer[rx_index++] = rx_byte;
//        }
//            else
//            {
//                rx_buffer[rx_index] = '\0';  // 强制结束字符串
//                //strcpy(rx_buffer_main, rx_buffer);
//                ProcessCommand_ready = 1;   // 处理指令
//                //rx_index = 0;                // 重置缓冲区索引
//                goto RESTART_RECEIVE; // 跳过存储
//            }
//        }
//        

//        
//        
//        RESTART_RECEIVE:
//        HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
//    }
//    

//}


void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart == &huart1) {
        // 新增：强制缓冲区保护
        if (rx_index >= MAX_COMMAND - 3) {
            
            rx_buffer[rx_index] = '\0';  // 字符串结束
            ProcessCommand_ready = 1;    // 标记命令完成
            rx_index = 0;                // 重置缓冲区索引
            
            
            // 缓冲区已满或已终止，丢弃新数据
            goto RESTART_RECEIVE;
        }

        if (rx_byte == '\n' || rx_byte == '\r') {
            if (rx_index > 0) {
                rx_buffer[rx_index] = '\0';
                ProcessCommand_ready = 1;
                // 不要在这里重置 rx_index！
            }
        } else {
            rx_buffer[rx_index++] = rx_byte; // 安全写入
        }

        RESTART_RECEIVE:
        HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
    }
}


//void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
//{
//    if (huart == &huart1) {
//        HAL_UART_Transmit(&huart1, (uint8_t*)&rx_byte, 1, 100); // 回显收到的字节
//        HAL_UART_Receive_IT(&huart1, (uint8_t*)&rx_byte, 1);
//    }
//}












//void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
//{
//    if (huart == &huart1) {
//        // 清除所有可能的错误标志
//        __HAL_UART_CLEAR_FLAG(huart, 
//            UART_CLEAR_NEF | UART_CLEAR_OREF | 
//            UART_CLEAR_PEF | UART_CLEAR_FEF | 
//            UART_CLEAR_RTOF | UART_CLEAR_IDLEF);
//        
//        rx_index = 0; // 重置缓冲区
//        HAL_UART_Receive_IT(&huart1, &rx_byte, 1); // 重启接收
//    }
//}


void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    if(huart == &huart1) {
        
        
           uint32_t error_flags = huart->ErrorCode;
        // 打印错误信息
        if (error_flags & HAL_UART_ERROR_FE) {
            printf("UART Frame Error detected!\n");
        }
        if (error_flags & HAL_UART_ERROR_ORE) {
            printf("UART Overrun Error detected!\n");
        }
        if (error_flags & HAL_UART_ERROR_NE) {
            printf("UART Noise Error detected!\n");
        }
        if (error_flags & HAL_UART_ERROR_PE) {
            printf("UART Parity Error detected!\n");
        }
        
        
        
        // 1. 清除所有错误标志（关键！）
        __HAL_UART_CLEAR_FLAG(huart, 
            UART_CLEAR_OREF |   // 溢出错误
            UART_CLEAR_NEF  |   // 噪声错误
            UART_CLEAR_FEF  |   // 帧错误
            UART_CLEAR_PEF);    // 奇偶错误
        __HAL_UART_CLEAR_OREFLAG(huart);
        // 2. 强制重置接收状态
        huart->RxState = HAL_UART_STATE_READY;
        huart->RxXferCount = 1; // 重置为单字节接收
        //rx_index = 0; // 重置缓冲区
        // 3. 立即重启接收（关键！）
        HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
        
        return_state=HAL_UART_Receive_IT(&huart1, &rx_byte,1);
	if(return_state!=HAL_OK)
	{
		//解除忙状态（由ORE导致，清零ORE位）
		if(return_state == HAL_BUSY)
		{
			//清除ORE错误
//			__HAL_UART_CLEAR_OREFLAG(&huart1);//清楚ORE标志位
//			huart1.RxState=HAL_UART_STATE_READY;
			huart1.Lock=HAL_UNLOCKED;
			//重新开始接收
			return_state=HAL_UART_Receive_IT(&huart1, &rx_byte,1);
		}
	}

    }
}



int fputc(int ch, FILE *f)
{
HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, 0xffff);
return ch;
}

static const char *FaultName(uint8_t code);

static void PrintStatus(void)
{
    printf("voltage=%.2fV current=%.2fA target_power=%.1fW actual_power=%.2fW PWM=%d/1000 fault=%s\r\n",
           voltage_valve, current_valve, power_target_valve, power_valve,
           pwm_current, FaultName(fault_code));
}

static const char *FaultName(uint8_t code)
{
    switch (code)
    {
        case FAULT_CODE_OVERCURRENT:
            return "short_circuit_peak";
        case FAULT_CODE_OVERPOWER:
            return "overpower";
        case FAULT_CODE_ADC_ERROR:
            return "adc_error";
        case FAULT_CODE_SUSTAINED_OVERCURRENT:
            return "sustained_overcurrent";
        default:
            return "none";
    }
}

void Fault_Report_main(void)
{
    uint8_t code;
    uint16_t trip_raw;

    if (!fault_report_pending)
    {
        return;
    }

    __disable_irq();
    code = fault_code;
    trip_raw = fault_trip_adc_raw;
    fault_report_pending = 0U;
    __enable_irq();

    printf("FAULT=%s trip_raw=%u trip_current=%.2fA\r\n",
           FaultName(code), (unsigned int)trip_raw,
           (float)trip_raw / 4096.0f * 3.3f * 20.0f);
}

void ProcessCommand(char *cmd)
{   
    
    HAL_TIM_Base_Stop_IT(&htim14);         // 先停止
    __HAL_TIM_SET_COUNTER(&htim14, 0);     // 清零
    HAL_TIM_Base_Start_IT(&htim14);        // 再启动
    
    if(ProcessCommand_ready==0) return;
    else ProcessCommand_ready=0;

    // 先处理紧急停止状态

    //printf("Processing command: %s\r\n", cmd); // 调试输出

    // 处理双参数命令
    if (sscanf(cmd, "%s %d", motor_type_s, &motor_speed_int) == 2)
    {
        if(strcmp(motor_type_s, "setpower") == 0)
        {
            if (!fault_latched)
            {
                serial_stop_latched = (motor_speed_int == 0) ? 1U : 0U;
                SetPower_target(motor_speed_int);
            }
            PrintStatus();
        }

        if(strcmp(motor_type_s, "setspeed") == 0)
        {
            if (!fault_latched)
            {
                serial_stop_latched = (motor_speed_int == 0) ? 1U : 0U;
                SetSpeed_target(motor_speed_int);
            }
            PrintStatus();
        }

        if((strcmp(motor_type_s, "setg1") == 0) ||
           (strcmp(motor_type_s, "setg2") == 0) ||
           (strcmp(motor_type_s, "setg3") == 0) ||
           (strcmp(motor_type_s, "setg4") == 0))
        {
            printf("Direct gate commands are disabled\r\n");
        }
        
//Set_Tim3_Ch1_G3_DutyPercent(0);//低电平打开mos

//Set_Tim3_Ch2_G1_DutyPercent(0);//高电平打开mos

//Set_Tim1_Ch4_G2_DutyPercent(xx);//G2关闭
//    
//Set_Tim1_Ch1_G4_DutyPercent(xx);//G3导通
        
        
        
        
        
        
    }
    
    // 处理单参数命令
    if (sscanf(cmd, "%s", motor_type_s) == 1)
    {
        if(strcmp(motor_type_s, "unlock") == 0)
        {
            if (Motor_ClearFault())
            {
                emergencystatus=0;
                printf("FAULT=none unlocked\r\n");
            }
            else
            {
                printf("FAULT=%s unlock_rejected current=%.2fA\r\n",
                       FaultName(fault_code), current_valve);
            }
        }
        else if(strcmp(motor_type_s, "emergencystop") == 0)
        {
            serial_stop_latched=1;
            SetPower_target(0);
            emergencystatus=1;
            printf("Emergency stop activated\r\n");
        }
        else if(strcmp(motor_type_s, "check") == 0)
        {
            PrintStatus();
            
//            printf("current_valve=%.2f\r\n", current_valve);//在输出端产生乱码
//            printf("voltage_valve=%.2f\r\n", voltage_valve);
            
        }

    }
    
    


    
    
}

// 定时器更新中断回调（由 HAL_TIM_IRQHandler 调用）
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM14)
    {
        // 停止定时器（避免重复触发，因为是单次任务）
        HAL_TIM_Base_Stop_IT(htim);
        // 触发用户定义的 4 秒到期函数
        //SetPWM_target(0);
    }
}








    

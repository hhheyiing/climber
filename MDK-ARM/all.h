#ifndef ALL
#define ALL
#include "main.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include "main.h"
#include "adc.h"
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"
extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim14;
extern UART_HandleTypeDef huart1;
extern volatile uint8_t rx_byte;
extern int rx_index ;
void TIM1_Init();
void TIM3_Init();
extern char rx_buffer[];
extern char rx_buffer_main[];
extern volatile int ProcessCommand_ready;
extern volatile uint32_t last_command_time ; // 最后一次收到指令的时间（ms）
extern volatile uint8_t serial_control_active;
extern volatile int pwm_target;
extern volatile int pwm_current;
extern volatile int motor_direction;
extern volatile uint8_t power_pi_reset;
extern volatile uint8_t control_mode;
extern volatile int speed_target_pwm;
extern volatile uint8_t serial_stop_latched;
extern volatile uint8_t fault_latched;
extern volatile uint8_t fault_code;
extern volatile uint8_t fault_report_pending;
extern volatile uint16_t fault_trip_adc_raw;
extern int emergencystatus; 
extern int auto_stop_atzerospeed_tick;
extern int speed_equal_zero;
extern volatile int lock_status;
extern volatile uint16_t testbuffer[];
extern float current_valve;
extern float voltage_valve;
extern float power_valve;
extern float power_target_valve;
#define MAX_COMMAND 20
#define PWM_LIMIT_PERMILLE 950
#define PWM_RAMP_STEP_PERMILLE 10
#define PWM_RAMP_INTERVAL_MS 22U
#define SERIAL_CONTROL_TIMEOUT_MS 5000U
#define CONTROL_MODE_STOP  0U
#define CONTROL_MODE_POWER 1U
#define CONTROL_MODE_SPEED 2U
#define FAULT_CODE_NONE        0U
#define FAULT_CODE_OVERCURRENT 1U
#define FAULT_CODE_OVERPOWER   2U
#define FAULT_CODE_ADC_ERROR   3U
#define FAULT_CODE_SUSTAINED_OVERCURRENT 4U

void Set_Tim1_Ch1_G4_DutyPercent(uint16_t permille);// 0..1000


void Set_Tim1_Ch4_G2_DutyPercent(uint16_t permille);// 0..1000


void Set_Tim3_Ch1_G3_DutyPercent(uint16_t permille);// 0..1000

void Set_Tim3_Ch2_G1_DutyPercent(uint16_t permille);// 0..1000

void SetPower_target(int x);
void SetSpeed_target(int x);
void SetMotor(int x) ;
void Motor_FaultShutdown(uint8_t code);
uint8_t Motor_ClearFault(void);

void ChangePWM_main();
void Mechanical_Brake_unlock();


void Mechanical_Brake_lockup();

void ProcessCommand(char *cmd);
void Fault_Report_main(void);

void button_main();
void auto_stop_atzerospeed();
void charge_at_lockup();
void Get_current_and_protect();
void ADC_init();
void Set_Tim1_Ch1_G4_DutyPercent(uint16_t permille);// 0..1000


void Set_Tim1_Ch4_G2_DutyPercent(uint16_t permille);// 0..1000

void Set_Tim3_Ch1_G3_DutyPercent(uint16_t permille);// 0..1000

void Set_Tim3_Ch2_G1_DutyPercent(uint16_t permille);// 0..1000



#endif // ALL

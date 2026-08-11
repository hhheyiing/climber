#include "all.h"

#include <math.h>   // 用于 round()
volatile int pwm_target=0;
volatile int pwm_current=0;
volatile int motor_direction=0;
volatile uint8_t power_pi_reset=1;
volatile uint8_t control_mode=CONTROL_MODE_STOP;
volatile int speed_target_pwm=0;
volatile uint8_t fault_latched=0U;
volatile uint8_t fault_code=FAULT_CODE_NONE;
volatile uint8_t fault_report_pending=0U;
volatile uint16_t fault_trip_adc_raw=0U;
float power_target_valve=0.0f;
volatile int lock_status=0;
volatile uint8_t rx_byte;
int rx_index = 0;
int speed_equal_zero=0;
int auto_stop_atzerospeed_tick=0;
char rx_buffer[100];
char rx_buffer_main[100];

static void ForceAllMosOff(void)
{
    /* HIN is active high and LIN# is active low. */
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 0U);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, 0U);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, htim3.Init.Period + 1U);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, htim1.Init.Period + 1U);
}

void Motor_FaultShutdown(uint8_t code)
{
    if (!fault_latched)
    {
        fault_code = code;
        fault_report_pending = 1U;
    }

    fault_latched = 1U;
    serial_stop_latched = 1U;
    control_mode = CONTROL_MODE_STOP;
    motor_direction = 0;
    power_target_valve = 0.0f;
    speed_target_pwm = 0;
    pwm_target = 0;
    pwm_current = 0;
    power_pi_reset = 1U;

    __HAL_ADC_DISABLE_IT(&hadc1, ADC_IT_AWD1);
    ForceAllMosOff();
    HAL_GPIO_WritePin(braker_GPIO_Port, braker_Pin, GPIO_PIN_SET);
    lock_status = 1;
}

uint8_t Motor_ClearFault(void)
{
    if (!fault_latched)
    {
        return 1U;
    }

    if (fault_code == FAULT_CODE_ADC_ERROR)
    {
        return 0U;
    }

    if (current_valve > 2.0f)
    {
        return 0U;
    }

    ForceAllMosOff();
    HAL_GPIO_WritePin(braker_GPIO_Port, braker_Pin, GPIO_PIN_SET);
    lock_status = 1;
    control_mode = CONTROL_MODE_STOP;
    motor_direction = 0;
    power_target_valve = 0.0f;
    speed_target_pwm = 0;
    pwm_target = 0;
    pwm_current = 0;
    power_pi_reset = 1U;
    serial_stop_latched = 1U;
    fault_code = FAULT_CODE_NONE;
    fault_trip_adc_raw = 0U;
    fault_report_pending = 0U;
    fault_latched = 0U;

    __HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_AWD1);
    __HAL_ADC_ENABLE_IT(&hadc1, ADC_IT_AWD1);
    return 1U;
}

static void SetStopTarget(void)
{
    if (fault_latched)
    {
        ForceAllMosOff();
        HAL_GPIO_WritePin(braker_GPIO_Port, braker_Pin, GPIO_PIN_SET);
        lock_status = 1;
        return;
    }

    control_mode = CONTROL_MODE_STOP;
    motor_direction = 0;
    power_target_valve = 0.0f;
    speed_target_pwm = 0;
    pwm_target = 0;
    power_pi_reset = 1;

    if (pwm_current == 0)
    {
        SetMotor(0);
        Mechanical_Brake_lockup();
    }
}




void Motor_up_rotation(int x)     //PWM->G1 G3   G2关闭 G3导通   //输入需要大于0  缩放输入范围
{
    
if (x < 0) x = 0;
if (x > PWM_LIMIT_PERMILLE) x = PWM_LIMIT_PERMILLE;  // 为自举充电保留至少5%关断时间
    


Set_Tim3_Ch1_G3_DutyPercent(x);//低电平打开mos

Set_Tim3_Ch2_G1_DutyPercent(x);//高电平打开mos

Set_Tim1_Ch4_G2_DutyPercent(0);//G2关闭
    
Set_Tim1_Ch1_G4_DutyPercent(0);//G3导通


}



void Motor_down_rotation(int x)     //PWM->G1 G3   G2关闭 G3导通
{
    int xx=0;
    if (x < 0) x = 0;
    if (x > PWM_LIMIT_PERMILLE) x = PWM_LIMIT_PERMILLE;
    xx = x;


Set_Tim3_Ch1_G3_DutyPercent(0);//低电平打开mos

Set_Tim3_Ch2_G1_DutyPercent(0);//高电平打开mos

Set_Tim1_Ch4_G2_DutyPercent(xx);//G2关闭
    
Set_Tim1_Ch1_G4_DutyPercent(xx);//G3导通

}




void SetMotor(int x) //不要直接使用
{
    if (fault_latched)
    {
        ForceAllMosOff();
        return;
    }
    
    if (x>=0)
    {
        Motor_up_rotation(x);

    }
    else
    {
        
        Motor_down_rotation(abs(x));
    
    }
    

}

void SetPower_target(int x)
{
    int requested_percent;

    if (fault_latched)
    {
        return;
    }

    if (x < -100) x = -100;
    if (x > 100) x = 100;

    if (x == 0)
    {
        SetStopTarget();
        return;
    }

    control_mode = CONTROL_MODE_POWER;
    motor_direction = (x > 0) ? 1 : -1;
    speed_target_pwm = 0;
    requested_percent = abs(x);
    if (motor_direction < 0)
    {
        requested_percent = requested_percent * 8 / 10;
    }

    power_target_valve = (float)requested_percent * 1300.0f / 100.0f;
    power_pi_reset = 1;

}

void SetSpeed_target(int x)
{
    int requested_percent;
    int requested_permille;

    if (fault_latched)
    {
        return;
    }

    if (x < -100) x = -100;
    if (x > 100) x = 100;

    if (x == 0)
    {
        SetStopTarget();
        return;
    }

    control_mode = CONTROL_MODE_SPEED;
    motor_direction = (x > 0) ? 1 : -1;
    requested_percent = abs(x);
    requested_permille = requested_percent * 10;

    if (motor_direction < 0)
    {
        requested_permille = requested_permille * 8 / 10;
    }

    if (requested_permille > PWM_LIMIT_PERMILLE) requested_permille = PWM_LIMIT_PERMILLE;

    power_target_valve = 0.0f;
    speed_target_pwm = motor_direction * requested_permille;
    pwm_target = speed_target_pwm;
    power_pi_reset = 1;
}

void ChangePWM_main()
{
    static uint32_t last_update_tick = 0U;
    uint32_t now = HAL_GetTick();

    if (fault_latched)
    {
        ForceAllMosOff();
        HAL_GPIO_WritePin(braker_GPIO_Port, braker_Pin, GPIO_PIN_SET);
        lock_status = 1;
        return;
    }

    if ((now - last_update_tick) < PWM_RAMP_INTERVAL_MS)
    {
        return;
    }
    last_update_tick = now;

    if (pwm_current < pwm_target)
    {
        pwm_current += PWM_RAMP_STEP_PERMILLE;
        if (pwm_current > pwm_target) pwm_current = pwm_target;
    }
    if (pwm_current > pwm_target)
    {
        pwm_current -= PWM_RAMP_STEP_PERMILLE;
        if (pwm_current < pwm_target) pwm_current = pwm_target;
    }

    if(pwm_current!=0)
    {
        Mechanical_Brake_unlock();
    }

    SetMotor(pwm_current);

    if ((control_mode == CONTROL_MODE_STOP) &&
        (pwm_current == 0) && (pwm_target == 0))
    {
        Mechanical_Brake_lockup();
    }

}









void Motor_coasting()  //滑行有危险
    
{


    Set_Tim3_Ch2_G1_DutyPercent(0);

    Set_Tim1_Ch4_G2_DutyPercent(0);
    
    Set_Tim3_Ch1_G3_DutyPercent(1000);
    
    Set_Tim1_Ch1_G4_DutyPercent(1000);

}

void Motor_stop()  //刹车易过热
    
{
    
    Set_Tim3_Ch2_G1_DutyPercent(0);

    Set_Tim1_Ch4_G2_DutyPercent(0);
    
    Set_Tim3_Ch1_G3_DutyPercent(0);
    
    Set_Tim1_Ch1_G4_DutyPercent(0);

}

void Mechanical_Brake_unlock()   //释放机械刹车
{
if(fault_latched) return;
HAL_GPIO_WritePin(braker_GPIO_Port,braker_Pin,GPIO_PIN_RESET);
    if(lock_status==1) HAL_Delay(400);
lock_status=0;

}


void Mechanical_Brake_lockup()
{
HAL_GPIO_WritePin(braker_GPIO_Port,braker_Pin,GPIO_PIN_SET);
lock_status=1;
}

void auto_stop_atzerospeed()
{
    if ((control_mode == CONTROL_MODE_STOP) &&
        (pwm_current == 0) && (pwm_target == 0))
    {
        speed_equal_zero = 1;
        Mechanical_Brake_lockup();
    }
    else
    {
        speed_equal_zero = 0;
    }
}






//void Set_Tim1_Ch1_G4_DutyPercent(uint8_t percent);//低电平打开mos


//void Set_Tim1_Ch4_G2_DutyPercent(uint8_t percent);//高电平打开mos


//void Set_Tim3_Ch1_G3_DutyPercent(uint8_t percent);//低电平打开mos

//void Set_Tim3_Ch2_G1_DutyPercent(uint8_t percent);//高电平打开mos

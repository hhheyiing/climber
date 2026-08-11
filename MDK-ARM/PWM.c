
#include "all.h"





void TIM1_Init()
{
    Set_Tim1_Ch1_G4_DutyPercent(0);//G4 低电平有效
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    
    Set_Tim1_Ch4_G2_DutyPercent(0);//G2 高电平有效
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
    
    __HAL_TIM_MOE_ENABLE(&htim1);//可能不需要
    


}


void TIM3_Init()
{
    Set_Tim3_Ch1_G3_DutyPercent(0);//G3 低电平有效
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
    
    Set_Tim3_Ch2_G1_DutyPercent(0);//G1 高电平有效
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
    __HAL_TIM_MOE_ENABLE(&htim1);//可能不需要
    
    
}




static uint32_t PermilleToPulse(TIM_HandleTypeDef *htim, uint16_t permille)
{
    if (permille > PWM_LIMIT_PERMILLE) permille = PWM_LIMIT_PERMILLE;
    return (htim->Init.Period + 1U) * permille / 1000U;
}

void Set_Tim1_Ch1_G4_DutyPercent(uint16_t permille)//低电平打开mos
{
    uint32_t pulse = PermilleToPulse(&htim1, permille);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, pulse);
}

void Set_Tim1_Ch4_G2_DutyPercent(uint16_t permille)//高电平打开mos
{
    uint32_t pulse = PermilleToPulse(&htim1, permille);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, pulse);
}

void Set_Tim3_Ch1_G3_DutyPercent(uint16_t permille)//低电平打开mos
{
    uint32_t pulse = PermilleToPulse(&htim3, permille);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, pulse);
}

void Set_Tim3_Ch2_G1_DutyPercent(uint16_t permille)//高电平打开mos
{
    uint32_t pulse = PermilleToPulse(&htim3, permille);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, pulse);
}


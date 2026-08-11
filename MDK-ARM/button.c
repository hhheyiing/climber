#include "all.h"
uint8_t up_Pin_status=0;  //1为按下  0为没有按下
uint8_t down_Pin_status=0;  //1为按下  0为没有按下
void button_main()
{
  up_Pin_status=0;
  down_Pin_status=0;

  if (fault_latched || emergencystatus || serial_control_active ||
      serial_stop_latched)
  {
    return;
  }

 if(HAL_GPIO_ReadPin(GPIOA,up_Pin)==0)
 {
     
  HAL_Delay(7);
  if(HAL_GPIO_ReadPin(GPIOA,up_Pin)==0)
  {
    up_Pin_status=1;

  }
  else down_Pin_status=0;
 
 }

 
  if(HAL_GPIO_ReadPin(GPIOA,down_Pin)==0)
 {
     
  HAL_Delay(7);
  if(HAL_GPIO_ReadPin(GPIOA,down_Pin)==0)
  {
    down_Pin_status=1;

  }
  else up_Pin_status=0;
 
 }
 
 //HAL_Delay(1000);
 if(up_Pin_status==1 && down_Pin_status==1)
 {
    //printf("stop\n");
    SetPower_target(0);

 }
 
  if(up_Pin_status==1 && down_Pin_status==0)
 {
    //printf("up\n");
    SetPower_target(70);

 }
 
   if(up_Pin_status==0 && down_Pin_status==1)
 {
    //printf("down\n");
    SetPower_target(-70);

 }

  if(up_Pin_status==0 && down_Pin_status==0)
  {
    SetPower_target(0);
  }










}

#include "all.h"
void charge()
{
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_14, GPIO_PIN_SET);

}

void uncharge()
{
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_14, GPIO_PIN_RESET);

}


void charge_at_lockup()
{
if(lock_status==1)
{
    charge();
}
else
{
    uncharge();
}

}
/* 最小中断向量：HAL 只需要 SysTick；其余用启动文件的弱定义 */
#include "stm32f4xx_hal.h"

void SysTick_Handler(void)
{
    HAL_IncTick();
}

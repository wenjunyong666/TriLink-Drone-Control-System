//========================================================================
//  爱好者电子工作室-淘宝 https://devotee.taobao.com/
//  STM32四轴爱好者QQ群: 810149456
//  作者：小刘
//  电话:13728698082
//  邮箱:1042763631@qq.com
//  日期：2018.05.17
//  版本：V1.0
//========================================================================
#include "stm32f4xx_hal.h"
#include "LED.h"
#include "ALL_DATA.h"
#include "ANO_DT.h"
#include "main.h"

sLED LED = {300,AllFlashLight};

void PilotLED(void)
{
  uint32_t tick = HAL_GetTick();
  uint32_t flash_time;
  uint8_t led_on_phase;

  LED.status = AllFlashLight;
  flash_time = (ALL_flag.unlock != 0U) ? 200U : 600U;
  LED.FlashTime = (uint16_t)flash_time;
  led_on_phase = (uint8_t)(((tick / flash_time) & 0x01U) != 0U);

  if (led_on_phase != 0U)
  {
    LED1_L();
    LED2_L();
    LED3_L();
    LED4_L();
  }
  else
  {
    LED1_H();
    LED2_H();
    LED3_H();
    LED4_H();
  }
}

/**************************END OF FILE*********************************/



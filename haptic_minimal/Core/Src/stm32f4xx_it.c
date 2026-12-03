#include "main.h"
#include "stm32f4xx_it.h"
#include "haptic_config.h"
#if HAPTIC_ENABLE_SENSOR_STREAM
#include "sensor_stream.h"
#endif

void NMI_Handler(void) { Error_Handler(); }
void HardFault_Handler(void) { Error_Handler(); }
void MemManage_Handler(void) { Error_Handler(); }
void BusFault_Handler(void) { Error_Handler(); }
void UsageFault_Handler(void) { Error_Handler(); }
void SVC_Handler(void) {}
void DebugMon_Handler(void) {}
void PendSV_Handler(void) {}

void SysTick_Handler(void)
{
    HAL_IncTick();
#if HAPTIC_ENABLE_SENSOR_STREAM
    SensorStream_Tick();
#endif
}

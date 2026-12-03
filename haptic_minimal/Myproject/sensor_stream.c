#include "sensor_stream.h"
#include "haptic_config.h"

#if HAPTIC_ENABLE_SENSOR_STREAM
#include "link.h"
#include <math.h>
#include <string.h>

static UART_HandleTypeDef uart1;
static DMA_HandleTypeDef tx_dma;
static volatile float pending_torque_nm, pending_angle_deg;
static volatile enum { WAIT_FIRST_SAMPLE, SAMPLE_AVAILABLE, SAMPLE_CONSUMED } sample_state;

HAL_StatusTypeDef SensorStream_Init(void)
{
    GPIO_InitTypeDef gpio = {0};
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_DMA2_CLK_ENABLE();
    __HAL_RCC_USART1_CLK_ENABLE();

    gpio.Pin = GPIO_PIN_6;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOB, &gpio);

    tx_dma.Instance = DMA2_Stream7;
    tx_dma.Init.Channel = DMA_CHANNEL_4;
    tx_dma.Init.Direction = DMA_MEMORY_TO_PERIPH;
    tx_dma.Init.PeriphInc = DMA_PINC_DISABLE;
    tx_dma.Init.MemInc = DMA_MINC_ENABLE;
    tx_dma.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    tx_dma.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    tx_dma.Init.Mode = DMA_NORMAL;
    tx_dma.Init.Priority = DMA_PRIORITY_LOW;
    tx_dma.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    HAL_StatusTypeDef status = HAL_DMA_Init(&tx_dma);
    if (status != HAL_OK) {
        return status;
    }

    __HAL_LINKDMA(&uart1, hdmatx, tx_dma);
    uart1.Instance = USART1;
    uart1.Init.BaudRate = 460800;
    uart1.Init.WordLength = UART_WORDLENGTH_8B;
    uart1.Init.StopBits = UART_STOPBITS_1;
    uart1.Init.Parity = UART_PARITY_NONE;
    uart1.Init.Mode = UART_MODE_TX;
    uart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    uart1.Init.OverSampling = UART_OVERSAMPLING_16;
    status = HAL_UART_Init(&uart1);
    if (status == HAL_OK) {
        HAL_NVIC_SetPriority(DMA2_Stream7_IRQn, 5, 0);
        HAL_NVIC_SetPriority(USART1_IRQn, 5, 0);
        HAL_NVIC_EnableIRQ(DMA2_Stream7_IRQn);
        HAL_NVIC_EnableIRQ(USART1_IRQn);
    }
    return status;
}

void DMA2_Stream7_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&tx_dma);
}

void USART1_IRQHandler(void)
{
    HAL_UART_IRQHandler(&uart1);
}

void SensorStream_Publish(float torque_nm, float relative_angle_deg)
{
    float torque = isfinite(torque_nm) ? torque_nm : NAN;
    float angle = isfinite(relative_angle_deg) ? relative_angle_deg : NAN;
    /* SysTick must see torque and angle from the same acquisition. */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    pending_torque_nm = torque;
    pending_angle_deg = angle;
    sample_state = SAMPLE_AVAILABLE;
    __set_PRIMASK(primask);
}

void SensorStream_Tick(void)
{
    /* A5 5A | little-endian float32 torque, angle | CRC-16/CCITT-FALSE, low byte first. */
    enum { CRC_OFFSET = 10 };
    static uint8_t frame[CRC_OFFSET + 2] = {0xA5, 0x5A};
    if (sample_state == WAIT_FIRST_SAMPLE) {
        return;
    }
    bool fresh = sample_state == SAMPLE_AVAILABLE;
    if (HAL_UART_GetState(&uart1) == HAL_UART_STATE_READY) {
        float torque = fresh ? pending_torque_nm : NAN;
        float angle = fresh ? pending_angle_deg : NAN;
        memcpy(frame + 2, &torque, sizeof(torque));
        memcpy(frame + 6, &angle, sizeof(angle));
        uint16_t crc = link_crc(frame, CRC_OFFSET);
        frame[CRC_OFFSET] = (uint8_t)crc;
        frame[CRC_OFFSET + 1] = (uint8_t)(crc >> 8);
        if (HAL_UART_Transmit_DMA(&uart1, frame, sizeof(frame)) == HAL_OK) {
            sample_state = SAMPLE_CONSUMED;
        }
    }
}
#endif

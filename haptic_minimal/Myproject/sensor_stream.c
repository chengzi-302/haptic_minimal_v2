#include "sensor_stream.h"
#include "haptic_config.h"

#if HAPTIC_ENABLE_SENSOR_STREAM
#include "link.h"
#include <math.h>
#include <string.h>

static UART_HandleTypeDef uart1;
static DMA_HandleTypeDef tx_dma;
static volatile float pending_torque_nm, pending_angle_deg;
static volatile uint32_t pending_sample_ms;
static volatile uint16_t pending_raw_adc = SENSOR_STREAM_RAW_INVALID;
static volatile uint16_t pending_zero_adc_q4 = SENSOR_STREAM_ZERO_INVALID;
static volatile enum { WAIT_FIRST_SAMPLE, SAMPLE_AVAILABLE, SAMPLE_CONSUMED } sample_state;

#if HAPTIC_ENABLE_SCOPE_PWM
enum { PWM_FRAME_SIZE = 8, PWM_CRC_OFFSET = 6, RX_CAP = 32 };
static volatile uint8_t rx_data[RX_CAP];
static volatile uint8_t rx_head, rx_tail;
static volatile bool rx_reset;
static uint8_t pwm_reply[PWM_FRAME_SIZE] = {0xB5, 0x5B};
static volatile bool reply_pending;

static uint16_t read_le16(const uint8_t *bytes)
{
    return (uint16_t)((uint16_t)bytes[0] | ((uint16_t)bytes[1] << 8));
}

static void write_le16(uint8_t *bytes, uint16_t value)
{
    bytes[0] = (uint8_t)value;
    bytes[1] = (uint8_t)(value >> 8);
}

bool SensorStream_TakePwm(uint16_t *token, uint16_t *request)
{
    static uint8_t frame[PWM_FRAME_SIZE];
    static size_t length;
    if (rx_reset) {
        uint32_t mask = __get_PRIMASK();
        __disable_irq();
        rx_tail = rx_head;
        rx_reset = false;
        __set_PRIMASK(mask);
        length = 0;
        return false;
    }
    while (rx_tail != rx_head && !rx_reset) {
        frame[length++] = rx_data[rx_tail];
        rx_tail = (uint8_t)((rx_tail + 1U) % RX_CAP);
        if (length < sizeof(frame)) {
            continue;
        }
        if (frame[0] == 0xC3 && frame[1] == 0x3C &&
            link_crc(frame, PWM_CRC_OFFSET) == read_le16(frame + PWM_CRC_OFFSET)) {
            *token = read_le16(frame + 2);
            *request = read_le16(frame + 4);
            length = 0;
            return true;
        }
        memmove(frame, frame + 1, --length);
    }
    return false;
}

void SensorStream_ReplyPwm(uint16_t token, uint16_t value)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    write_le16(pwm_reply + 2, token);
    write_le16(pwm_reply + 4, value);
    write_le16(pwm_reply + PWM_CRC_OFFSET, link_crc(pwm_reply, PWM_CRC_OFFSET));
    reply_pending = true;
    __set_PRIMASK(mask);
}
#endif

HAL_StatusTypeDef SensorStream_Init(void)
{
    GPIO_InitTypeDef gpio = {0};
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_DMA2_CLK_ENABLE();
    __HAL_RCC_USART1_CLK_ENABLE();

    gpio.Pin = GPIO_PIN_6;
#if HAPTIC_ENABLE_SCOPE_PWM
    gpio.Pin |= GPIO_PIN_7;
#endif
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
#if HAPTIC_ENABLE_SCOPE_PWM
    uart1.Init.Mode = UART_MODE_TX_RX;
#endif
    uart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    uart1.Init.OverSampling = UART_OVERSAMPLING_16;
    status = HAL_UART_Init(&uart1);
    if (status == HAL_OK) {
#if HAPTIC_ENABLE_SCOPE_PWM
        __HAL_UART_ENABLE_IT(&uart1, UART_IT_RXNE);
#endif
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
#if HAPTIC_ENABLE_SCOPE_PWM
    /* Receive through RXNE without sharing the USART3 HAL callbacks. */
    uint32_t status = USART1->SR;
    if (status & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE)) {
        uint8_t value = (uint8_t)USART1->DR;
        uint8_t next = (uint8_t)((rx_head + 1U) % RX_CAP);
        if ((status & (USART_SR_ORE | USART_SR_FE | USART_SR_NE)) || next == rx_tail) {
            rx_reset = true;
        } else if (status & USART_SR_RXNE) {
            rx_data[rx_head] = value;
            rx_head = next;
        }
    }
#endif
    HAL_UART_IRQHandler(&uart1);
}

void SensorStream_Publish(float torque_nm, float relative_angle_deg,
                          uint16_t raw_adc_counts, uint16_t zero_adc_q4)
{
    float torque = isfinite(torque_nm) ? torque_nm : NAN;
    float angle = isfinite(relative_angle_deg) ? relative_angle_deg : NAN;
    /* SysTick must see torque, angle and ADC diagnostics from the same acquisition. */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    pending_torque_nm = torque;
    pending_angle_deg = angle;
    pending_raw_adc = raw_adc_counts;
    pending_zero_adc_q4 = zero_adc_q4;
    pending_sample_ms = HAL_GetTick();
    sample_state = SAMPLE_AVAILABLE;
    __set_PRIMASK(primask);
}

void SensorStream_Tick(void)
{
    /* A7 7A | LE uint32 sample tick | LE float32 torque, angle |
     * LE uint16 raw_adc, zero_adc_q4 | LE CRC-16/CCITT-FALSE. */
    enum { CRC_OFFSET = 18 };
    static uint8_t frame[CRC_OFFSET + 2];
    static uint32_t last_telemetry_ms;
    if (HAL_UART_GetState(&uart1) != HAL_UART_STATE_READY) {
        return;
    }
#if HAPTIC_ENABLE_SCOPE_PWM
    if (reply_pending) {
        /* DMA owns frame until completion; the main loop may update pwm_reply meanwhile. */
        memcpy(frame, pwm_reply, PWM_FRAME_SIZE);
        if (HAL_UART_Transmit_DMA(&uart1, frame, PWM_FRAME_SIZE) == HAL_OK) {
            reply_pending = false;
        }
        return;
    }
#endif
    uint32_t now = HAL_GetTick();
    if (sample_state == WAIT_FIRST_SAMPLE ||
        (uint32_t)(now - last_telemetry_ms) < HAPTIC_SENSOR_STREAM_PERIOD_MS) {
        return;
    }
    bool fresh = sample_state == SAMPLE_AVAILABLE;
    frame[0] = 0xA7;
    frame[1] = 0x7A;
    uint32_t sample_ms = fresh ? pending_sample_ms : now;
    float torque = fresh ? pending_torque_nm : NAN;
    float angle = fresh ? pending_angle_deg : NAN;
    uint16_t raw_adc = fresh ? pending_raw_adc : (uint16_t)SENSOR_STREAM_RAW_INVALID;
    uint16_t zero_adc_q4 = pending_zero_adc_q4;
    memcpy(frame + 2, &sample_ms, sizeof(sample_ms));
    memcpy(frame + 6, &torque, sizeof(torque));
    memcpy(frame + 10, &angle, sizeof(angle));
    memcpy(frame + 14, &raw_adc, sizeof(raw_adc));
    memcpy(frame + 16, &zero_adc_q4, sizeof(zero_adc_q4));
    uint16_t crc = link_crc(frame, CRC_OFFSET);
    frame[CRC_OFFSET] = (uint8_t)crc;
    frame[CRC_OFFSET + 1] = (uint8_t)(crc >> 8);
    if (HAL_UART_Transmit_DMA(&uart1, frame, sizeof(frame)) == HAL_OK) {
        last_telemetry_ms = now;
        sample_state = SAMPLE_CONSUMED;
    }
}
#endif

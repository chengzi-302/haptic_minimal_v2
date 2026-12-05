#include "closed_loop.h"
#include "angle.h"
#include "haptic_config.h"
#if HAPTIC_ENABLE_SENSOR_STREAM
#include "sensor_stream.h"
#endif
#include "pwm_control.h"
#include "torque.h"
#include <math.h>
#include <string.h>
#if HAPTIC_ENABLE_USART3
#include "link.h"
#elif HAPTIC_ENABLE_TORQUE_STREAM
#include <stdio.h>
#endif

/* Watch diagnostics. Check status alongside the last successful sample. */
volatile AngleSample angle_sample;
volatile TorqueSample torque_sample;
volatile HAL_StatusTypeDef angle_status = HAL_ERROR;
volatile HAL_StatusTypeDef torque_status = HAL_ERROR;
volatile HAL_StatusTypeDef pwm_status = HAL_ERROR;
volatile float torque_zero_adc_counts = TORQUE_ZERO_ADC_COUNTS;
volatile uint16_t applied_pwm_permille;
volatile uint32_t closed_loop_faults;

static Controller ctrl;
static bool angle_ready, torque_ready;
static uint32_t last_sample_ms;
static uint32_t last_acquisition_ms;
static uint16_t active_pwm;

#if HAPTIC_ENABLE_SENSOR_STREAM
static HAL_StatusTypeDef sensor_stream_status = HAL_ERROR;
#endif

#if HAPTIC_BENCH_PWM_MAX_PERMILLE
/* Keil Watch setpoint: 0 requests zero analog output, 1000 requests full scale. */
volatile uint16_t pwm_request_permille = 0;
#endif

#if HAPTIC_TORQUE_AUTO_ZERO && !HAPTIC_COMMISSIONED
#define TORQUE_BOOT_SETTLE_MS 250U
#define TORQUE_BOOT_TARE_TIMEOUT_MS 4000U
#define TORQUE_ZERO_SAMPLES   32U
volatile HAL_StatusTypeDef torque_tare_status = HAL_ERROR;

static struct {
    uint32_t started_ms;
    uint32_t sum;
    float startup_zero;
    uint16_t min;
    uint16_t max;
    unsigned count;
    bool active;
    bool startup;
    bool startup_zero_valid;
    bool left_home;
} torque_tare;

static void reset_torque_tare_samples(void)
{
    torque_tare.sum = 0;
    torque_tare.min = UINT16_MAX;
    torque_tare.max = 0;
    torque_tare.count = 0;
}

static void start_torque_tare(uint32_t now, bool startup)
{
    torque_tare.started_ms = now;
    reset_torque_tare_samples();
    torque_tare.active = true;
    torque_tare.startup = startup;
    torque_tare_status = HAL_BUSY;
}

static void finish_torque_tare(HAL_StatusTypeDef status)
{
    torque_tare.active = false;
    torque_tare_status = status;
}

static void collect_torque_tare(uint32_t now, const AngleSample *angle, bool angle_valid,
                                uint16_t raw, bool torque_valid)
{
    bool pwm_is_zero = pwm_status == HAL_OK && active_pwm == 0;
#if HAPTIC_BENCH_PWM_MAX_PERMILLE
    pwm_is_zero = pwm_is_zero && pwm_request_permille == 0;
#endif
    if (!pwm_is_zero) {
        torque_tare.left_home = false;
        if (torque_tare.active) {
            finish_torque_tare(HAL_ERROR);
        }
        return;
    }

    const bool startup = torque_tare.active && torque_tare.startup;
    const float from_home = fabsf(angle->shaft_relative_deg);
    if (startup) {
        const uint32_t elapsed = now - torque_tare.started_ms;
        if (elapsed >= TORQUE_BOOT_TARE_TIMEOUT_MS) {
            finish_torque_tare(HAL_TIMEOUT);
            return;
        }
        if (elapsed < TORQUE_BOOT_SETTLE_MS) {
            return;
        }
        if (!torque_valid || !angle_valid || from_home > HAPTIC_TORQUE_TARE_HOME_BAND_DEG) {
            reset_torque_tare_samples();
            return;
        }
    } else {
        if (!torque_tare.startup_zero_valid) {
            return;
        }
        if (angle_valid && from_home >= HAPTIC_TORQUE_TARE_EXCURSION_DEG) {
            torque_tare.left_home = true;
        }
        if (!torque_tare.left_home || !angle_valid || !torque_valid ||
            from_home > HAPTIC_TORQUE_TARE_HOME_BAND_DEG ||
            fabsf((float)raw - torque_tare.startup_zero) > HAPTIC_TORQUE_TARE_MAX_SHIFT_COUNTS ||
            fabsf((float)raw - torque_zero_adc_counts) > HAPTIC_TORQUE_TARE_MAX_SHIFT_COUNTS) {
            if (torque_tare.active) {
                finish_torque_tare(HAL_ERROR);
            }
            return;
        }
        if (!torque_tare.active) {
            start_torque_tare(now, false);
        }
    }
    if (raw < torque_tare.min) {
        torque_tare.min = raw;
    }
    if (raw > torque_tare.max) {
        torque_tare.max = raw;
    }
    if ((unsigned)(torque_tare.max - torque_tare.min) > HAPTIC_TORQUE_TARE_MAX_SPAN_COUNTS) {
        if (startup) {
            reset_torque_tare_samples();
        } else {
            finish_torque_tare(HAL_ERROR);
        }
        return;
    }
    if (!startup && (uint32_t)(now - torque_tare.started_ms) < HAPTIC_TORQUE_TARE_RETURN_SETTLE_MS) {
        return;
    }
    torque_tare.sum += raw;
    if (++torque_tare.count < TORQUE_ZERO_SAMPLES) {
        return;
    }
    const float zero = (float)torque_tare.sum / TORQUE_ZERO_SAMPLES;
    HAL_StatusTypeDef status = Torque_SetZeroCounts(zero);
    if (status == HAL_OK) {
        torque_zero_adc_counts = zero;
        torque_tare.left_home = false;
        if (startup) {
            torque_tare.startup_zero = zero;
            torque_tare.startup_zero_valid = true;
        }
    }
    finish_torque_tare(status);
}
#endif

static bool write_pwm(float duty)
{
    if (!isfinite(duty) || duty < 0.0f || duty > 1.0f) {
        return false;
    }
    uint16_t permille = (uint16_t)(duty * 1000.0f + 0.5f);
    if (permille != active_pwm || pwm_status != HAL_OK) {
        pwm_status = PwmControl_SetDutyPermille(permille);
        active_pwm = pwm_status == HAL_OK ? permille : 0;
        applied_pwm_permille = active_pwm;
    }
    return pwm_status == HAL_OK;
}

#if HAPTIC_ENABLE_SCOPE_PWM
static bool scope_pwm_active;
static uint32_t scope_pwm_last_ms;

static void poll_scope_pwm(uint32_t now)
{
    if (scope_pwm_active && (uint32_t)(now - scope_pwm_last_ms) >= HAPTIC_SCOPE_PWM_TIMEOUT_MS) {
        pwm_request_permille = 0;
        if (write_pwm(0.0f)) {
            scope_pwm_active = false;
        }
    }
    uint16_t token, request;
    if (sensor_stream_status != HAL_OK || !SensorStream_TakePwm(&token, &request)) {
        return;
    }
    uint16_t result = SCOPE_PWM_REJECTED;
    if (request == SCOPE_PWM_QUERY) {
        result = HAPTIC_BENCH_PWM_MAX_PERMILLE;
    } else if (request == SCOPE_PWM_REFRESH) {
        if (scope_pwm_active && pwm_status == HAL_OK) {
            scope_pwm_last_ms = now;
            result = applied_pwm_permille;
        }
    } else if (request == 0) {
        pwm_request_permille = 0;
        scope_pwm_active = !write_pwm(0.0f);
        result = scope_pwm_active ? SCOPE_PWM_REJECTED : 0;
    } else if (request <= HAPTIC_BENCH_PWM_MAX_PERMILLE && pwm_request_permille == 0) {
        scope_pwm_active = true;
        scope_pwm_last_ms = now;
        if (write_pwm((float)request / 1000.0f)) {
            result = applied_pwm_permille;
        } else {
            scope_pwm_active = !write_pwm(0.0f);
        }
    }
    SensorStream_ReplyPwm(token, result);
}
#endif

#if HAPTIC_ENABLE_SENSOR_STREAM
static uint16_t encode_zero_adc_q4(void)
{
    float zero = torque_zero_adc_counts;
#if HAPTIC_TORQUE_AUTO_ZERO && !HAPTIC_COMMISSIONED
    if (!torque_tare.startup_zero_valid && zero == TORQUE_ZERO_ADC_COUNTS) {
        return (uint16_t)SENSOR_STREAM_ZERO_INVALID;
    }
#endif
    if (!isfinite(zero) || zero < 0.0f || zero > 4095.0f) {
        return (uint16_t)SENSOR_STREAM_ZERO_INVALID;
    }
    return (uint16_t)(zero * (float)SENSOR_STREAM_ZERO_SCALE + 0.5f);
}
#endif

static void read_sensors(uint32_t *now, bool control_due)
{
    AngleSample angle = {0};
    TorqueSample torque = {0};
    if (angle_ready) {
        angle_status = Angle_Read(&angle);
        if (angle_status == HAL_OK) {
            angle_sample = angle;
        }
    }
    if (torque_ready) {
        if (!HAPTIC_COMMISSIONED) {
            torque_status = Torque_SetZeroCounts(torque_zero_adc_counts);
        }
        if (torque_status == HAL_OK || HAPTIC_COMMISSIONED) {
            torque_status = Torque_Read(&torque);
            if (torque_status == HAL_OK) {
                torque_sample = torque;
            }
        }
    }
    *now = HAL_GetTick();
    bool angle_valid = angle_status == HAL_OK;
    bool torque_valid = torque_status == HAL_OK &&
                        torque.raw_counts >= HAPTIC_ADC_MIN_COUNT &&
                        torque.raw_counts <= HAPTIC_ADC_MAX_COUNT;
    if (control_due && HAPTIC_COMMISSIONED && !(ctrl.faults & ERR_CONFIG)) {
        ct_sample(&ctrl, *now, torque.raw_counts, angle.raw_counts, angle_valid && torque_valid);
    }
#if HAPTIC_ENABLE_SENSOR_STREAM
    if (sensor_stream_status == HAL_OK) {
        /* Keep rail readings visible on the bench scope while preserving
         * strict ADC bounds for commissioned closed-loop control. */
        bool stream_torque_ok = HAPTIC_COMMISSIONED ? torque_valid : (torque_status == HAL_OK);
        uint16_t stream_raw = (torque_status == HAL_OK) ? torque.raw_counts
                                                        : (uint16_t)SENSOR_STREAM_RAW_INVALID;
        SensorStream_Publish(stream_torque_ok ? torque.torque_nm : NAN,
                             angle_valid ? angle.shaft_relative_deg : NAN,
                             stream_raw,
                             encode_zero_adc_q4());
    }
#endif
#if HAPTIC_TORQUE_AUTO_ZERO && !HAPTIC_COMMISSIONED
    if (control_due) {
        collect_torque_tare(*now, &angle, angle_valid, torque.raw_counts, torque_valid);
    }
#endif
}

#if HAPTIC_ENABLE_USART3 || HAPTIC_ENABLE_TORQUE_STREAM
static UART_HandleTypeDef uart;
static uint32_t last_telemetry_ms;

static HAL_StatusTypeDef init_usart3(uint32_t mode, uint32_t pins)
{
    GPIO_InitTypeDef gpio = {0};
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_USART3_CLK_ENABLE();
    gpio.Pin = pins;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = GPIO_AF7_USART3;
    HAL_GPIO_Init(GPIOB, &gpio);

    uart.Instance = USART3;
    uart.Init.BaudRate = 115200;
    uart.Init.WordLength = UART_WORDLENGTH_8B;
    uart.Init.StopBits = UART_STOPBITS_1;
    uart.Init.Parity = UART_PARITY_NONE;
    uart.Init.Mode = mode;
    uart.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    uart.Init.OverSampling = UART_OVERSAMPLING_16;
    return HAL_UART_Init(&uart);
}

void USART3_IRQHandler(void)
{
    HAL_UART_IRQHandler(&uart);
}
#endif

#if HAPTIC_ENABLE_USART3
#define RX_CAP 512U
#define TX_SLOTS 8U
#define TX_CAP 384U

static RobotLink link_state;
volatile HAL_StatusTypeDef link_uart_status = HAL_ERROR;
static uint8_t rx_byte, rx_data[RX_CAP];
static volatile uint16_t rx_head, rx_tail;
static volatile bool rx_overflow, uart_failed, tx_busy;
static struct { char data[TX_CAP]; uint16_t length; } tx[TX_SLOTS];
static volatile uint8_t tx_head, tx_tail;

static bool session_seed(uint32_t *seed)
{
    __HAL_RCC_RNG_CLK_ENABLE();
    RNG->CR = RNG_CR_RNGEN;
    uint32_t start = HAL_GetTick();
    bool ready = false;
    do {
        uint32_t status = RNG->SR;
        if (status & (RNG_SR_SECS | RNG_SR_CECS | RNG_SR_SEIS | RNG_SR_CEIS)) {
            break;
        }
        if (status & RNG_SR_DRDY) {
            *seed = RNG->DR;
            ready = true;
            break;
        }
    } while ((uint32_t)(HAL_GetTick() - start) < 10U);
    RNG->CR = 0;
    __HAL_RCC_RNG_CLK_DISABLE();
    return ready;
}

static bool init_uart(void)
{
    uint32_t seed;
    if (!session_seed(&seed)) {
        return false;
    }
    link_init(&link_state, seed);
    link_uart_status = init_usart3(UART_MODE_TX_RX, GPIO_PIN_10 | GPIO_PIN_11);
    if (link_uart_status != HAL_OK) {
        return false;
    }
    link_uart_status = HAL_UART_Receive_IT(&uart, &rx_byte, 1);
    if (link_uart_status != HAL_OK) {
        return false;
    }
    HAL_NVIC_SetPriority(USART3_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(USART3_IRQn);
    return true;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *handle)
{
    if (handle != &uart) {
        return;
    }
    uint16_t next = (uint16_t)((rx_head + 1U) % RX_CAP);
    if (next == rx_tail) {
        rx_overflow = true;
    } else {
        rx_data[rx_head] = rx_byte;
        __DMB();
        rx_head = next;
    }
    if (HAL_UART_Receive_IT(handle, &rx_byte, 1) != HAL_OK) {
        uart_failed = true;
    }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *handle)
{
    if (handle == &uart) {
        tx_tail = (uint8_t)((tx_tail + 1U) % TX_SLOTS);
        __DMB();
        tx_busy = false;
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *handle)
{
    if (handle == &uart) {
        uart_failed = true;
    }
}

static bool send_frame(const char *frame)
{
    size_t length = strlen(frame);
    uint8_t next = (uint8_t)((tx_head + 1U) % TX_SLOTS);
    if (length >= TX_CAP || next == tx_tail) {
        return false;
    }
    memcpy(tx[tx_head].data, frame, length);
    tx[tx_head].length = (uint16_t)length;
    __DMB();
    tx_head = next;
    return true;
}

static void service_tx(void)
{
    if (!tx_busy && tx_tail != tx_head) {
        tx_busy = true;
        if (HAL_UART_Transmit_IT(&uart, (uint8_t *)tx[tx_tail].data,
                                tx[tx_tail].length) != HAL_OK) {
            uart_failed = true;
        }
    }
}

static void service_rx_fault(uint32_t now)
{
    HAL_NVIC_DisableIRQ(USART3_IRQn);
    link_overflow(&link_state, &ctrl);
    ct_step(&ctrl, now, write_pwm);
    link_uart_status = HAL_UART_Abort(&uart);
    __HAL_UART_CLEAR_OREFLAG(&uart);
    rx_tail = rx_head;
    tx_tail = tx_head;
    tx_busy = false;
    rx_overflow = false;
    uart_failed = false;
    HAL_NVIC_ClearPendingIRQ(USART3_IRQn);
    if (link_uart_status == HAL_OK) {
        link_uart_status = HAL_UART_Receive_IT(&uart, &rx_byte, 1);
    }
    if (link_uart_status == HAL_OK) {
        HAL_NVIC_EnableIRQ(USART3_IRQn);
    }
}

static void poll_link(uint32_t now)
{
    if (link_uart_status != HAL_OK) {
        return;
    }
    if (rx_overflow || uart_failed) {
        service_rx_fault(now);
        return;
    }
    for (unsigned count = 0; count < 128U && rx_tail != rx_head; ++count) {
        if (rx_overflow || uart_failed) {
            break;
        }
        __DMB();
        uint8_t byte = rx_data[rx_tail];
        rx_tail = (uint16_t)((rx_tail + 1U) % RX_CAP);
        link_byte(&link_state, &ctrl, now, byte, send_frame);
        if (link_state.pending) {
            ct_step(&ctrl, now, write_pwm);
            link_after_step(&link_state, &ctrl, send_frame);
        }
    }
    if ((uint32_t)(now - last_telemetry_ms) >= HAPTIC_TELEMETRY_MS) {
        last_telemetry_ms = now;
        unsigned count = (unsigned)((tx_head + TX_SLOTS - tx_tail) % TX_SLOTS);
        if (count < 3U) {
            link_telemetry(&link_state, &ctrl, now, send_frame);
        }
    }
    service_tx();
    if (rx_overflow || uart_failed) {
        service_rx_fault(HAL_GetTick());
    }
}
#elif HAPTIC_ENABLE_TORQUE_STREAM
volatile HAL_StatusTypeDef torque_uart_status = HAL_ERROR;

static void poll_torque_stream(uint32_t now)
{
    /* The UART interrupt reads this buffer until the transfer completes. */
    static char line[64];
    if ((uint32_t)(now - last_telemetry_ms) < HAPTIC_TELEMETRY_MS ||
        HAL_UART_GetState(&uart) != HAL_UART_STATE_READY) {
        return;
    }
    last_telemetry_ms = now;

    float torque_nm = torque_sample.torque_nm;
    int length;
    if (torque_status == HAL_OK && isfinite(torque_nm)) {
        length = snprintf(line, sizeof(line), "TORQUE,%.3f\r\n", (double)torque_nm);
    } else {
        length = snprintf(line, sizeof(line), "TORQUE,NA\r\n");
    }
    if (length > 0 && (size_t)length < sizeof(line)) {
        torque_uart_status = HAL_UART_Transmit_IT(&uart, (uint8_t *)line, (uint16_t)length);
    }
}
#endif

bool ClosedLoop_Init(void)
{
    pwm_status = PwmControl_Init();
    if (pwm_status != HAL_OK) {
        return false;
    }
    ct_init(&ctrl, &haptic_config);
    if (HAPTIC_COMMISSIONED &&
        (HAPTIC_ADC_MIN_COUNT < 1U || HAPTIC_ADC_MAX_COUNT > 4094U ||
         HAPTIC_ADC_MIN_COUNT >= HAPTIC_ADC_MAX_COUNT ||
         haptic_config.motion_trim_limit_a <= 0.0f ||
         haptic_config.torque_zero <= HAPTIC_ADC_MIN_COUNT ||
         haptic_config.torque_zero >= HAPTIC_ADC_MAX_COUNT ||
         haptic_config.angle_min_deg <= -180.0f || haptic_config.angle_max_deg >= 180.0f ||
         haptic_config.speed_limit_dps * (float)haptic_config.sample_timeout_ms >= 180000.0f)) {
        ct_trip(&ctrl, ERR_CONFIG);
    }
    angle_status = Angle_Init();
    angle_ready = angle_status == HAL_OK;
    torque_status = Torque_Init();
    torque_ready = torque_status == HAL_OK;
    if (HAPTIC_COMMISSIONED && torque_ready) {
        torque_nm_per_count = haptic_config.torque_nm_per_count;
        torque_zero_adc_counts = haptic_config.torque_zero;
        torque_status = Torque_SetZeroCounts(haptic_config.torque_zero);
        torque_ready = torque_status == HAL_OK;
    }
#if HAPTIC_ENABLE_USART3
    if (!init_uart()) {
        ct_trip(&ctrl, ERR_RX);
    }
#elif HAPTIC_ENABLE_TORQUE_STREAM
    torque_uart_status = init_usart3(UART_MODE_TX, GPIO_PIN_10);
    if (torque_uart_status == HAL_OK) {
        HAL_NVIC_SetPriority(USART3_IRQn, 5, 0);
        HAL_NVIC_EnableIRQ(USART3_IRQn);
    }
#endif
#if HAPTIC_ENABLE_SENSOR_STREAM
    sensor_stream_status = SensorStream_Init();
#endif
#if HAPTIC_TORQUE_AUTO_ZERO && !HAPTIC_COMMISSIONED
    if (torque_ready) {
        start_torque_tare(HAL_GetTick(), true);
    } else {
        torque_tare_status = torque_status;
    }
#endif
    closed_loop_faults = ctrl.faults;
    return true;
}

void ClosedLoop_Poll(void)
{
    uint32_t now = HAL_GetTick();
#if HAPTIC_ENABLE_SCOPE_PWM
    poll_scope_pwm(now);
#endif
#if !HAPTIC_BENCH_PWM_MAX_PERMILLE
    /* Enforce expiry before handling a sample or late command. */
    ct_step(&ctrl, now, write_pwm);
#endif
    /* Fast telemetry reuses the sensors without changing the control update interval. */
    bool control_due = (uint32_t)(now - last_sample_ms) >= HAPTIC_SAMPLE_MS;
    if (control_due || (HAPTIC_ENABLE_SENSOR_STREAM &&
        (uint32_t)(now - last_acquisition_ms) >= HAPTIC_ACQUISITION_MS)) {
        last_acquisition_ms = now;
        read_sensors(&now, control_due);
    }
    if (control_due) {
        last_sample_ms = now;
#if HAPTIC_BENCH_PWM_MAX_PERMILLE
#if HAPTIC_ENABLE_SCOPE_PWM
        if (!scope_pwm_active)
#endif
        {
            /* Sensor status is diagnostic during the manual PWM signal check. */
            uint16_t request = pwm_request_permille;
            if (request > HAPTIC_BENCH_PWM_MAX_PERMILLE) {
                (void)write_pwm(0.0f);
                pwm_status = HAL_ERROR;
                pwm_request_permille = 0;
            } else if ((request != active_pwm || pwm_status != HAL_OK) &&
                       !write_pwm((float)request / 1000.0f)) {
                pwm_request_permille = 0;
            }
        }
#else
        ct_step(&ctrl, now, write_pwm);
#endif
    }
#if HAPTIC_ENABLE_USART3
    poll_link(now);
    if (ctrl.state == CT_FAULT) {
        ct_step(&ctrl, HAL_GetTick(), write_pwm);
    }
#elif HAPTIC_ENABLE_TORQUE_STREAM
    poll_torque_stream(now);
#endif
    closed_loop_faults = ctrl.faults;
}

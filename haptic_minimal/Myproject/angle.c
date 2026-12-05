#include "angle.h"

#define ANGLE_CS_PIN             GPIO_PIN_12
#define ANGLE_SCK_PIN            GPIO_PIN_13
#define ANGLE_MISO_PIN           GPIO_PIN_14
#define ANGLE_MOSI_PIN           GPIO_PIN_15
#define ANGLE_MOSI_MODE_MASK     (3UL << 30)
#define ANGLE_MOSI_MODE_SPI      (2UL << 30)
#define ANGLE_SPI_TIMEOUT_MS     2U

#define TLE_READ_ANGLE           0x8021U
#define TLE_READ_STATUS          0x8001U
#define TLE_NO_ERRORS            0xF000U
#define TLE_VALID_ANGLE          0x1000U
#define TLE_RESPONSE_MASK        0x0F00U
#define TLE_ANGLE_MASK           0x7FFFU
#define TLE_COUNTS_PER_TURN      32768L
#define TLE_HALF_TURN            (TLE_COUNTS_PER_TURN / 2L)
#define TLE_DEGREES_PER_COUNT    (360.0f / (float)TLE_COUNTS_PER_TURN)

static SPI_HandleTypeDef angle_spi;
static uint8_t angle_initialized;
static uint8_t have_previous_angle;
static uint16_t previous_counts;
static int64_t relative_counts;

static void angle_bus_delay(void)
{
    volatile uint32_t cycles;

    /* At least 128 CPU cycles, covering the SSC minimum CSQ off time. */
    for (cycles = 0U; cycles < 128U; ++cycles)
    {
        __NOP();
    }
}

static HAL_StatusTypeDef angle_read_register(uint16_t command, uint16_t frame[2])
{
    HAL_StatusTypeDef status;
    uint32_t primask;

    HAL_GPIO_WritePin(GPIOB, ANGLE_CS_PIN, GPIO_PIN_RESET);
    angle_bus_delay();
    /* Guard the 3 us command + DATA-line turnaround so no ISR stretches PB15
     * push-pull output while TLE5012B begins driving the shared SSC line. */
    primask = __get_PRIMASK();
    __disable_irq();
    status = HAL_SPI_Transmit(&angle_spi, (uint8_t *)&command, 1U,
                              ANGLE_SPI_TIMEOUT_MS);
    if (status == HAL_OK)
    {
        /* PB15 and PB14 share the bidirectional SSC data line on the board. */
        GPIOB->MODER &= ~ANGLE_MOSI_MODE_MASK;
    }
    __set_PRIMASK(primask);
    if (status == HAL_OK)
    {
        angle_bus_delay();
        frame[0] = 0xFFFFU;
        frame[1] = 0xFFFFU;
        status = HAL_SPI_Receive(&angle_spi, (uint8_t *)frame, 2U,
                                 ANGLE_SPI_TIMEOUT_MS);
    }

    angle_bus_delay();
    HAL_GPIO_WritePin(GPIOB, ANGLE_CS_PIN, GPIO_PIN_SET);
    angle_bus_delay();
    GPIOB->MODER = (GPIOB->MODER & ~ANGLE_MOSI_MODE_MASK) | ANGLE_MOSI_MODE_SPI;
    return status;
}

static uint8_t tle_crc8(uint16_t command, uint16_t data)
{
    const uint8_t bytes[4] = { (uint8_t)(command >> 8), (uint8_t)command,
                               (uint8_t)(data >> 8), (uint8_t)data };
    uint8_t crc = 0xFFU;
    uint32_t i;
    uint32_t bit;

    for (i = 0U; i < 4U; ++i)
    {
        crc ^= bytes[i];
        for (bit = 0U; bit < 8U; ++bit)
        {
            if ((crc & 0x80U) != 0U)
            {
                crc = (uint8_t)((crc << 1) ^ 0x1DU);
            }
            else
            {
                crc = (uint8_t)(crc << 1);
            }
        }
    }
    return (uint8_t)(crc ^ 0xFFU);
}

HAL_StatusTypeDef Angle_Init(void)
{
    GPIO_InitTypeDef gpio = {0};
    HAL_StatusTypeDef status;

    angle_initialized = 0U;
    have_previous_angle = 0U;
    previous_counts = 0U;
    relative_counts = 0;

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_SPI2_CLK_ENABLE();
    HAL_GPIO_WritePin(GPIOB, ANGLE_CS_PIN, GPIO_PIN_SET);

    gpio.Pin = ANGLE_CS_PIN;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio);

    gpio.Pin = ANGLE_SCK_PIN;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Alternate = GPIO_AF5_SPI2;
    HAL_GPIO_Init(GPIOB, &gpio);

    gpio.Pin = ANGLE_MISO_PIN | ANGLE_MOSI_PIN;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOB, &gpio);

    angle_spi.Instance = SPI2;
    angle_spi.Init.Mode = SPI_MODE_MASTER;
    angle_spi.Init.Direction = SPI_DIRECTION_2LINES;
    angle_spi.Init.DataSize = SPI_DATASIZE_16BIT;
    angle_spi.Init.CLKPolarity = SPI_POLARITY_LOW;
    angle_spi.Init.CLKPhase = SPI_PHASE_2EDGE;
    angle_spi.Init.NSS = SPI_NSS_SOFT;
    angle_spi.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;
    angle_spi.Init.FirstBit = SPI_FIRSTBIT_MSB;
    angle_spi.Init.TIMode = SPI_TIMODE_DISABLE;
    angle_spi.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    angle_spi.Init.CRCPolynomial = 10U;
    status = HAL_SPI_Init(&angle_spi);
    if (status == HAL_OK)
    {
        uint16_t status_frame[2];
        HAL_Delay(10U);
        (void)angle_read_register(TLE_READ_STATUS, status_frame);
        angle_initialized = 1U;
    }
    return status;
}

HAL_StatusTypeDef Angle_Read(AngleSample *sample)
{
    uint16_t frame[2];
    uint16_t response;
    uint16_t counts;
    HAL_StatusTypeDef status = HAL_ERROR;
    uint32_t attempt;
    int32_t delta;

    if (sample == NULL || angle_initialized == 0U)
    {
        return HAL_ERROR;
    }

    for (attempt = 0U; attempt < 2U; ++attempt)
    {
        status = angle_read_register(TLE_READ_ANGLE, frame);
        if (status != HAL_OK)
        {
            continue;
        }

        /* One active-low response bit identifies the replying sensor. */
        response = (uint16_t)(~frame[1]) & TLE_RESPONSE_MASK;
        if (response == 0U || (response & (response - 1U)) != 0U ||
            (uint8_t)frame[1] != tle_crc8(TLE_READ_ANGLE, frame[0]))
        {
            status = HAL_ERROR;
            continue;
        }

        if ((frame[1] & TLE_NO_ERRORS) != TLE_NO_ERRORS)
        {
            /* Acknowledge sticky flags in STAT without overwriting frame[]. */
            uint16_t status_frame[2];
            (void)angle_read_register(TLE_READ_STATUS, status_frame);
        }

        /* Accept CRC-verified angle whenever STAT_ANG confirms valid CORDIC
         * output, even if magnet air-gap tolerance asserts S_MAGOL/STAT_ERR. */
        if ((frame[1] & TLE_VALID_ANGLE) != 0U)
        {
            status = HAL_OK;
            break;
        }
        status = HAL_ERROR;
    }

    if (status != HAL_OK)
    {
        return status;
    }

    counts = frame[0] & TLE_ANGLE_MASK;
    if (have_previous_angle != 0U)
    {
        delta = (int32_t)counts - (int32_t)previous_counts;
        if (delta >= TLE_HALF_TURN)
        {
            delta -= TLE_COUNTS_PER_TURN;
        }
        else if (delta < -TLE_HALF_TURN)
        {
            delta += TLE_COUNTS_PER_TURN;
        }
        relative_counts += delta;
    }
    have_previous_angle = 1U;
    previous_counts = counts;

    sample->raw_counts = counts;
    sample->shaft_deg = (float)counts * TLE_DEGREES_PER_COUNT;
    sample->shaft_relative_deg = (float)relative_counts * TLE_DEGREES_PER_COUNT;
    return HAL_OK;
}

#include "pwm_control.h"

/* TIM3 runs at 84 MHz. 84 MHz / (2 * 4200) gives 10 kHz center-aligned PWM. */
#define PWM_COUNTER_TOP        4200U
#define PWM_FULL_DUTY          1000U
#define PWM_OUTPUT_PIN         GPIO_PIN_6
#define BRAKE_LOW_PINS_A       GPIO_PIN_7
#define BRAKE_LOW_PINS_B       (GPIO_PIN_0 | GPIO_PIN_1)
#define BRAKE_HIGH_PINS_A      (GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10)
#define AUX_MOTOR_PINS_A       (GPIO_PIN_3 | GPIO_PIN_4)
#define PASSIVE_RELAY_PIN      GPIO_PIN_3
#define ACTIVE_RELAY_PIN       GPIO_PIN_5

static uint8_t pwm_initialized;
static uint8_t pwm_running;

static void ConfigurePwmPin(uint32_t mode)
{
    GPIO_InitTypeDef pins = {0};

    pins.Mode = mode;
    pins.Pull = GPIO_PULLUP;
    pins.Speed = GPIO_SPEED_FREQ_LOW;
    pins.Alternate = GPIO_AF2_TIM3;
    pins.Pin = PWM_OUTPUT_PIN;
    HAL_GPIO_Init(GPIOA, &pins);
}

void PwmControl_Stop(void)
{
    GPIO_InitTypeDef pins = {0};

    /* The board's analog output is zero when PA6 is high. Set the GPIO
     * output latch first so switching away from TIM3 does not drive it low. */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    HAL_GPIO_WritePin(GPIOA, PWM_OUTPUT_PIN, GPIO_PIN_SET);
    ConfigurePwmPin(GPIO_MODE_OUTPUT_PP);

    if (__HAL_RCC_TIM3_IS_CLK_ENABLED())
    {
        TIM3->CCER = 0U;
        CLEAR_BIT(TIM3->CR1, TIM_CR1_CEN);
        TIM3->DIER = 0U;
        TIM3->CCR1 = 0U;
        TIM3->EGR = TIM_EGR_UG;
        TIM3->SR = 0U;
    }

    /* Keep the original motor bridge and relay outputs inactive. */
    if (__HAL_RCC_TIM1_IS_CLK_ENABLED())
    {
        CLEAR_BIT(TIM1->BDTR, TIM_BDTR_MOE);
        CLEAR_BIT(TIM1->CR1, TIM_CR1_CEN);
        TIM1->DIER = 0U;
        TIM1->CCER = 0U;
    }

    __HAL_RCC_GPIOB_CLK_ENABLE();
    HAL_GPIO_WritePin(GPIOB, PASSIVE_RELAY_PIN | ACTIVE_RELAY_PIN | BRAKE_LOW_PINS_B,
                      GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, BRAKE_HIGH_PINS_A | AUX_MOTOR_PINS_A | BRAKE_LOW_PINS_A,
                      GPIO_PIN_RESET);

    pins.Mode = GPIO_MODE_OUTPUT_PP;
    pins.Pull = GPIO_PULLDOWN;
    pins.Speed = GPIO_SPEED_FREQ_LOW;
    pins.Pin = BRAKE_HIGH_PINS_A | AUX_MOTOR_PINS_A | BRAKE_LOW_PINS_A;
    HAL_GPIO_Init(GPIOA, &pins);
    pins.Pin = PASSIVE_RELAY_PIN | ACTIVE_RELAY_PIN | BRAKE_LOW_PINS_B;
    HAL_GPIO_Init(GPIOB, &pins);

    pwm_running = 0U;
    __DSB();
}

HAL_StatusTypeDef PwmControl_Init(void)
{
    PwmControl_Stop();
    __HAL_RCC_TIM3_CLK_ENABLE();
    __HAL_RCC_TIM3_FORCE_RESET();
    __HAL_RCC_TIM3_RELEASE_RESET();

    TIM3->PSC = 0U;
    TIM3->ARR = PWM_COUNTER_TOP;
    TIM3->CR1 = TIM_CR1_CMS_0 | TIM_CR1_ARPE;

    /* PWM mode 1 with CCR1 preload for running duty changes. */
    TIM3->CCMR1 = TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1PE;
    TIM3->CCR1 = 0U;
    TIM3->EGR = TIM_EGR_UG;
    TIM3->SR = 0U;

    pwm_initialized = 1U;
    return HAL_OK;
}

HAL_StatusTypeDef PwmControl_SetDutyPermille(uint16_t duty)
{
    uint32_t compare;

    if (duty > PWM_FULL_DUTY)
    {
        PwmControl_Stop();
        return HAL_ERROR;
    }
    if (duty == 0U)
    {
        PwmControl_Stop();
        return HAL_OK;
    }
    if (pwm_initialized == 0U || !__HAL_RCC_TIM3_IS_CLK_ENABLED())
    {
        PwmControl_Stop();
        return HAL_ERROR;
    }

    compare = ((uint32_t)duty * PWM_COUNTER_TOP + PWM_FULL_DUTY / 2U) /
              PWM_FULL_DUTY;
    if (duty == PWM_FULL_DUTY)
    {
        /* CCR1 above ARR keeps active-low PA6 continuously low at full scale. */
        compare = PWM_COUNTER_TOP + 1U;
    }
    TIM3->CCR1 = compare;
    if (pwm_running == 0U)
    {
        /* Start from the bottom of the center-aligned cycle, also after a stop. */
        CLEAR_BIT(TIM3->CR1, TIM_CR1_CMS);
        CLEAR_BIT(TIM3->CR1, TIM_CR1_DIR);
        SET_BIT(TIM3->CR1, TIM_CR1_CMS_0);
        TIM3->CNT = 0U;
        TIM3->EGR = TIM_EGR_UG;
        TIM3->SR = 0U;
        TIM3->CCER = TIM_CCER_CC1E | TIM_CCER_CC1P;
        ConfigurePwmPin(GPIO_MODE_AF_PP);
        SET_BIT(TIM3->CR1, TIM_CR1_CEN);
        pwm_running = 1U;
    }
    return HAL_OK;
}

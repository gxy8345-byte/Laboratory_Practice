#include "stm32f429xx.h"
#include <stdint.h>

#define CYCLE_MS       2000U
#define MIN_ON_MS       100U
#define ADC_MAX        4095U
#define DEBOUNCE_MS      30U
#define SAMPLE_MS        10U
#define LED1_PIN          0U
#define LED2_PIN          7U
#define BUTTON_PIN       13U
#define POT_CHANNEL       3U

/* Variables for MCUViewer. LED values are the GPIO output commands. */
volatile uint32_t g_adc_raw;
volatile uint32_t g_led1_ms = CYCLE_MS / 2U;
volatile uint32_t g_led2_ms = CYCLE_MS / 2U;
volatile uint32_t g_led1_on;
volatile uint32_t g_led2_on;
volatile uint32_t g_mode;       /* 0: fixed order. 1: swap order each cycle. */
volatile uint32_t g_cycle_count;
volatile uint32_t g_cycle_ms;

static volatile uint32_t millis;
static volatile uint32_t requested_led1_ms = CYCLE_MS / 2U;
static volatile uint32_t requested_mode;
static uint32_t led2_first;

static void ShowLED(uint32_t led1_on)
{
    g_led1_on = led1_on;
    g_led2_on = 1U - led1_on;

    /* Both LEDs are on GPIOB. Change their outputs in one register write. */
    GPIOB->BSRR = led1_on
        ? (1UL << LED1_PIN) | (1UL << (LED2_PIN + 16U))
        : (1UL << LED2_PIN) | (1UL << (LED1_PIN + 16U));
}

void TIM2_IRQHandler(void)
{
    TIM2->SR = 0U;
    ++millis;

    if (++g_cycle_ms == CYCLE_MS)
    {
        g_cycle_ms = 0U;
        ++g_cycle_count;

        /* Apply new settings at the cycle boundary. */
        g_led1_ms = requested_led1_ms;
        g_led2_ms = CYCLE_MS - g_led1_ms;
        if (g_mode != requested_mode)
        {
            g_mode = requested_mode;
            led2_first = 0U;
        }
        else if (g_mode != 0U)
        {
            led2_first ^= 1U;
        }

        ShowLED(1U - led2_first);
    }
    else if (g_cycle_ms == (led2_first ? g_led2_ms : g_led1_ms))
    {
        ShowLED(led2_first);
    }
}

static void GPIO_ADC_Init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN |
                    RCC_AHB1ENR_GPIOCEN;
    RCC->APB2ENR |= RCC_APB2ENR_ADC1EN;
    (void)RCC->AHB1ENR;
    (void)RCC->APB2ENR;

    const uint32_t led_fields = (3UL << (2U * LED1_PIN)) |
                                (3UL << (2U * LED2_PIN));
    GPIOB->BSRR = (1UL << (LED1_PIN + 16U)) | (1UL << (LED2_PIN + 16U));
    GPIOB->OTYPER &= ~((1UL << LED1_PIN) | (1UL << LED2_PIN));
    GPIOB->PUPDR &= ~led_fields;
    GPIOB->MODER = (GPIOB->MODER & ~led_fields) |
                   (1UL << (2U * LED1_PIN)) | (1UL << (2U * LED2_PIN));
    GPIOC->MODER &= ~(3UL << (2U * BUTTON_PIN));
    GPIOC->PUPDR &= ~(3UL << (2U * BUTTON_PIN));

    GPIOA->MODER |= 3UL << (2U * POT_CHANNEL);  /* PA3: analog input */
    GPIOA->PUPDR &= ~(3UL << (2U * POT_CHANNEL));
    ADC->CCR = (ADC->CCR & ~ADC_CCR_ADCPRE) | ADC_CCR_ADCPRE_0; /* PCLK2 / 4 */
    ADC1->CR1 = 0U;
    ADC1->SMPR2 = ADC_SMPR2_SMP3;  /* 480-cycle sample time */
    ADC1->SQR1 = 0U;              /* One conversion in the sequence */
    ADC1->SQR3 = POT_CHANNEL;
    ADC1->CR2 = ADC_CR2_ADON;
}

static void Timer_Init(void)
{
    SystemCoreClockUpdate();  /* CMSIS provides the AHB clock (HCLK). */
    RCC->DCKCFGR &= ~RCC_DCKCFGR_TIMPRE;
    const uint32_t ppre1 = (RCC->CFGR & RCC_CFGR_PPRE1) >> RCC_CFGR_PPRE1_Pos;
    const uint32_t timer_hz = ppre1 < 4U
        ? SystemCoreClock : SystemCoreClock >> (ppre1 - 4U);

    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
    (void)RCC->APB1ENR;

    TIM2->CR1 = 0U;
    TIM2->PSC = timer_hz / 1000000U - 1U;
    TIM2->ARR = 1000U - 1U;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->SR = 0U;
    TIM2->DIER = TIM_DIER_UIE;
    NVIC_EnableIRQ(TIM2_IRQn);
    ShowLED(1U);
    TIM2->CR1 = TIM_CR1_CEN;
}

static void PollButton(uint32_t now)
{
    static uint32_t candidate;
    static uint32_t stable;
    static uint32_t changed_at;
    const uint32_t pressed = (GPIOC->IDR & (1UL << BUTTON_PIN)) != 0U;

    if (pressed != candidate)
    {
        candidate = pressed;
        changed_at = now;
    }
    if (candidate != stable && now - changed_at >= DEBOUNCE_MS)
    {
        stable = candidate;
        if (stable)
        {
            requested_mode ^= 1U;
        }
    }
}

int main(void)
{
    GPIO_ADC_Init();
    Timer_Init();

    /* Allow the ADC to stabilize, then request the first sample. */
    while (millis < 2U) {}
    ADC1->CR2 |= ADC_CR2_SWSTART;

    uint32_t sampled_at = 0U;
    while (1)
    {
        const uint32_t now = millis;
        PollButton(now);

        if (now - sampled_at >= SAMPLE_MS && (ADC1->SR & ADC_SR_EOC))
        {
            sampled_at = now;
            g_adc_raw = ADC1->DR & ADC_MAX;
            requested_led1_ms = MIN_ON_MS +
                (g_adc_raw * (CYCLE_MS - 2U * MIN_ON_MS) + ADC_MAX / 2U) /
                ADC_MAX;
            ADC1->CR2 |= ADC_CR2_SWSTART;
        }
    }
}

#include "app_led.h"

#define LED_COUNT           8U
#define LED_ALL             0xFFU
#define SHIFT_INTERVAL_MS   200U
#define OVERRIDE_MS         5000U
#define BLUE_INTERVAL_MS    1000U
#define DEBOUNCE_MS         35U
#define ADC_INTERVAL_MS     10U
#define ADC_MAX             4095U
#define PWM_HZ              1000U

/* LED1 harus berada di sisi kanan secara fisik. */
static GPIO_TypeDef *const ledPorts[LED_COUNT] = {
    GPIOA, GPIOA, GPIOA, GPIOA, GPIOB, GPIOB, GPIOB, GPIOB
};
static const uint16_t ledPins[LED_COUNT] = {
    GPIO_PIN_4, GPIO_PIN_5, GPIO_PIN_6, GPIO_PIN_7,
    GPIO_PIN_0, GPIO_PIN_1, GPIO_PIN_2, GPIO_PIN_10
};

static ADC_HandleTypeDef *potAdc;
static uint32_t adcTick, shiftTick, overrideTick, button1Tick;
static uint32_t pwmPeriod, pwmLastCycle, pwmPhase, pwmOnCycles;
static uint8_t ledIndex, lastOutput;
static uint8_t button1Previous, button1Stable;
static uint8_t sequenceRunning, overrideActive;
volatile uint8_t button1Pressed = 0U;
volatile uint8_t button2Pressed = 0U;
volatile uint8_t button1Flag = 0U;
volatile uint8_t button2Flag = 0U;
static volatile uint8_t button2Pending;
static uint32_t button2Tick;

static void WriteLeds(uint8_t mask)
{
    for (uint8_t i = 0; i < LED_COUNT; i++) {
        HAL_GPIO_WritePin(ledPorts[i], ledPins[i],
                          (mask & (1U << i)) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
}

static void ReadPotentiometer(uint32_t now)
{
    if (now - adcTick < ADC_INTERVAL_MS) {
        return;
    }
    adcTick = now;

    if (HAL_ADC_Start(potAdc) == HAL_OK) {
        if (HAL_ADC_PollForConversion(potAdc, 1U) == HAL_OK) {
            uint32_t raw = HAL_ADC_GetValue(potAdc);
            pwmOnCycles = raw * pwmPeriod / ADC_MAX;
        }
        HAL_ADC_Stop(potAdc);
    }
}

static uint8_t IsButtonPressed(uint16_t pin)
{
    return HAL_GPIO_ReadPin(GPIOC, pin) == GPIO_PIN_RESET;
}

static void ReadButtons(uint32_t now)
{
    uint8_t pressed = IsButtonPressed(GPIO_PIN_15);
    button1Pressed = pressed;
    button2Pressed = IsButtonPressed(GPIO_PIN_14);

    if (pressed != button1Previous) {
        button1Previous = pressed;
        button1Tick = now;
    }

    if (pressed == button1Stable || now - button1Tick < DEBOUNCE_MS) {
        return;
    }

    button1Stable = pressed;
    if (!pressed) {
        return;
    }

    button1Flag = 1U;
    if (!overrideActive) {
        sequenceRunning = 1U;
        ledIndex = 0U;
        shiftTick = now;
    }
}

static uint8_t TakeButton2Event(void)
{
    /* Ambil dan hapus flag tanpa kehilangan interrupt di tengah operasi. */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint8_t pressed = button2Pending;
    button2Pending = 0U;
    __set_PRIMASK(primask);
    return pressed;
}

static void UpdateSequence(uint32_t now)
{
    if (TakeButton2Event() && !overrideActive) {
        overrideActive = 1U;
        overrideTick = now;
    }

    ReadButtons(now);

    if (overrideActive) {
        if (now - overrideTick >= OVERRIDE_MS) {
            overrideActive = 0U;
            shiftTick = now;
        }
    } else if (sequenceRunning && now - shiftTick >= SHIFT_INTERVAL_MS) {
        ledIndex = (ledIndex + 1U) % LED_COUNT;
        shiftTick = now;
    }
}

static void UpdatePwm(void)
{
    uint32_t cycle = DWT->CYCCNT;
    uint32_t elapsed = cycle - pwmLastCycle;
    pwmLastCycle = cycle;
    pwmPhase = (pwmPhase + elapsed % pwmPeriod) % pwmPeriod;

    uint8_t mask = 0U;
    uint32_t onCycles = pwmOnCycles;
    if (overrideActive) {
        mask = LED_ALL;
        /* Tetap terlihat saat potensiometer berada di posisi minimum. */
        if (onCycles < pwmPeriod / 10U) {
            onCycles = pwmPeriod / 10U;
        }
    } else if (sequenceRunning) {
        mask = (uint8_t)(1U << ledIndex);
    }

    uint8_t output = pwmPhase < onCycles ? mask : 0U;
    if (output != lastOutput) {
        WriteLeds(output);
        lastOutput = output;
    }
}

static void UpdateBlueLed(uint32_t now)
{
    uint32_t elapsed = now - overrideTick;
    uint8_t blueOn = overrideActive && ((elapsed / BLUE_INTERVAL_MS) % 2U == 0U);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, blueOn ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void InitButtons(void)
{
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_SYSCFG_CLK_ENABLE();

    GPIO_InitTypeDef button = {0};
    button.Pin = GPIO_PIN_15;
    button.Mode = GPIO_MODE_INPUT;
    button.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOC, &button);

    button.Pin = GPIO_PIN_14;
    button.Mode = GPIO_MODE_IT_FALLING;
    HAL_GPIO_Init(GPIOC, &button);

    button2Tick = HAL_GetTick() - DEBOUNCE_MS;
    __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_14);
    HAL_NVIC_SetPriority(EXTI15_10_IRQn, 2U, 0U);
    HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
}

void AppLed_Init(ADC_HandleTypeDef *adc)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET);
    GPIO_InitTypeDef blueLed = {0};
    blueLed.Pin = GPIO_PIN_1;
    blueLed.Mode = GPIO_MODE_OUTPUT_PP;
    blueLed.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &blueLed);

    potAdc = adc;
    pwmPeriod = SystemCoreClock / PWM_HZ;
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    pwmLastCycle = DWT->CYCCNT;
    WriteLeds(0U);
    InitButtons();
}

void AppLed_Update(void)
{
    uint32_t now = HAL_GetTick();
    UpdateSequence(now);
    UpdateBlueLed(now);
    ReadPotentiometer(now);
    UpdatePwm();
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == GPIO_PIN_14) {
        uint32_t now = HAL_GetTick();
        if (now - button2Tick >= DEBOUNCE_MS) {
            button2Tick = now;
            button2Flag = 1U;
            button2Pending = 1U;
        }
    }
}

#include "stm8s.h"
#include "stm8s_gpio.h"
#include "stm8s_adc1.h"
#include "stm8s_tim4.h"   // THIS IS REQUIRED


#define ADC_THRESHOLD 512 // Example threshold value for ADC reading

volatile uint32_t msTicks = 0;
volatile uint32_t stableCounter = 0;

uint8_t timerRunning = 0;
uint8_t faultState = 1; // 1 = fault ON, 0 = fault OFF

void GPIO_Config(void)
{
    GPIO_Init(GPIOC, GPIO_PIN_3, GPIO_MODE_OUT_PP_LOW_FAST); // Line fault LED
    GPIO_Init(GPIOB, GPIO_PIN_4, GPIO_MODE_OUT_PP_LOW_FAST); // Line OK LED
    GPIO_Init(GPIOD, GPIO_PIN_4, GPIO_MODE_OUT_PP_LOW_FAST); // relay
    GPIO_Init(GPIOC, GPIO_PIN_7, GPIO_MODE_OUT_PP_LOW_FAST);
    GPIO_Init(GPIOC, GPIO_PIN_6, GPIO_MODE_OUT_PP_LOW_FAST);
    
    GPIO_WriteHigh(GPIOC, GPIO_PIN_7);
    GPIO_WriteLow(GPIOC, GPIO_PIN_6);
}


void ADC_Config(void)
{
    ADC1_DeInit();

    ADC1_Init(ADC1_CONVERSIONMODE_SINGLE,
              ADC1_CHANNEL_2,   // initial channel
              ADC1_PRESSEL_FCPU_D18,
              ADC1_EXTTRIG_GPIO,
              DISABLE,
              ADC1_ALIGN_RIGHT,
              ADC1_SCHMITTTRIG_CHANNEL2,
              DISABLE);

    ADC1_Cmd(ENABLE);
}

uint16_t Read_ADC(uint8_t channel)
{
    ADC1_ConversionConfig(ADC1_CONVERSIONMODE_SINGLE, channel, ADC1_ALIGN_RIGHT);
    ADC1_StartConversion();

    while (!ADC1_GetFlagStatus(ADC1_FLAG_EOC));

    ADC1_ClearFlag(ADC1_FLAG_EOC);
    return ADC1_GetConversionValue();
}

void TIM4_Config(void)
{
    TIM4_TimeBaseInit(TIM4_PRESCALER_128, 125); // 1ms @ 16MHz
    TIM4_ITConfig(TIM4_IT_UPDATE, ENABLE);
    TIM4_Cmd(ENABLE);
}

INTERRUPT_HANDLER(TIM4_UPD_OVF_IRQHandler, 23)
{
    TIM4_ClearITPendingBit(TIM4_IT_UPDATE);

    msTicks++;

    if (timerRunning)
    {
        stableCounter++;

        if (stableCounter >= 300000) // 5 minutes
        {
            faultState = 0; // fault OFF

            GPIO_WriteLow(GPIOC, GPIO_PIN_3); // fault LED OFF

            // Optional: turn ON motor/relay
            GPIO_WriteHigh(GPIOB, GPIO_PIN_4); // line OK LED ON
            GPIO_WriteHigh(GPIOD, GPIO_PIN_4); // relay ON

            timerRunning = 0; // stop further counting
        }
    }
}

void main(void)
{
    GPIO_Config();
    ADC_Config();
    TIM4_Config();
    enableInterrupts();

        while (1)
    {
        GPIO_WriteHigh(GPIOB, GPIO_PIN_4);
        for (volatile long i = 0; i < 50000; i++);

        GPIO_WriteLow(GPIOB, GPIO_PIN_4);
        for (volatile long i = 0; i < 50000; i++);
    }

    while (1)
    {
        uint16_t bPhase = Read_ADC(ADC1_CHANNEL_3);
        uint16_t yPhase = Read_ADC(ADC1_CHANNEL_2);

        if ((bPhase > ADC_THRESHOLD) && (yPhase > ADC_THRESHOLD))
        {
            if (!timerRunning)
            {
                timerRunning = 1;
                stableCounter = 0;
            }



            GPIO_WriteLow(GPIOC, GPIO_PIN_3); // fault LED OFF
            GPIO_WriteHigh(GPIOB, GPIO_PIN_4); // line OK LED ON


        }
        else
        {
            // Reset everything
            timerRunning = 0;
            stableCounter = 0;

            faultState = 1;

            GPIO_WriteHigh(GPIOC, GPIO_PIN_3); // fault ON LED

            // Turn OFF motor/relay
            GPIO_WriteLow(GPIOB, GPIO_PIN_4); // line OK LED OFF
            GPIO_WriteLow(GPIOD, GPIO_PIN_4); // relay OFF
        }
    }
}
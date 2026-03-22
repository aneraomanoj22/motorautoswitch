#include "stm8s.h"
#include "stm8s_gpio.h"
#include "stm8s_clk.h"
#include "stm8s_tim4.h"
#include "stm8s_tim2.h"
#include "stm8s_adc1.h"
#include "stm8s_uart1.h"

/* ================= CONFIG ================= */

#define SAMPLES            200      // Samples per measurement period
#define AC_FREQ            50       // AC frequency in Hz (50 or 60)
#define SAMPLE_RATE        1000     // Samples per second per channel (Hz)
#define CYCLES_TO_MEASURE  5        // Number of AC cycles to measure

// Voltage scaling in 0.1V units: 5V * 100 (gain) = 500
#define ADC_VOLTAGE_SCALE  500
#define ADC_MAX            1023

#define VOLT_THRESHOLD     1800     // 180.0V in 0.1V units

// Calculate samples needed: cycles * samples_per_cycle * 2_channels
#define TOTAL_SAMPLES      (CYCLES_TO_MEASURE * (SAMPLE_RATE / AC_FREQ) * 2)

/* ================= GLOBALS ================= */

volatile uint32_t sumY = 0, sumB = 0;
volatile uint16_t count = 0;
volatile uint8_t ch_index = 0;

uint16_t rmsY = 0, rmsB = 0;
uint16_t OFFSET = 512;

/* Timer */
volatile uint32_t stableCounter = 0;
uint8_t timerRunning = 0;
uint8_t faultState = 1;

/* ================= FUNCTION PROTOTYPES ================= */

void CLK_Config(void);
void GPIO_Config(void);
void UART1_Config(void);
void UART1_SendChar(char c);
void UART1_SendString(const char *s);
void UART1_SendHex16(uint16_t v);
void UART1_SendDec(uint16_t v);
void ADC_Config(void);
void ADC_Calibration(void);
void TIM4_Config(void);
void TIM2_Config(void);
uint16_t isqrt(uint32_t num);

/* ================= MAIN ================= */

void main(void)
{
    CLK_Config();
    GPIO_Config();
    UART1_Config();
    TIM4_Config();
    ADC_Calibration();
    TIM2_Config();
    ADC_Config();

    enableInterrupts();
    UART1_SendString("ASMOTOR init\r\n");

    while(1)
    {
        if(count >= TOTAL_SAMPLES)
        {
            uint32_t meanY = sumY / count;
            uint32_t meanB = sumB / count;

            rmsY = isqrt(meanY);
            rmsB = isqrt(meanB);

            uint32_t voltageY10 = ((uint32_t)rmsY * ADC_VOLTAGE_SCALE) / ADC_MAX; // 0.1V units
            uint32_t voltageB10 = ((uint32_t)rmsB * ADC_VOLTAGE_SCALE) / ADC_MAX; // 0.1V units

            UART1_SendString("Y:"); UART1_SendHex16((uint16_t)voltageY10);
            UART1_SendString(" B:"); UART1_SendHex16((uint16_t)voltageB10);
            UART1_SendString("\r\n");

            /* ===== FAULT LOGIC ===== */
            if ((voltageY10 > VOLT_THRESHOLD) && (voltageB10 > VOLT_THRESHOLD))
            {
                if (!timerRunning)
                {
                    timerRunning = 1;
                    stableCounter = 0;
                }

                GPIO_WriteLow(GPIOD, GPIO_PIN_3);  // Fault LED OFF
                GPIO_WriteHigh(GPIOB, GPIO_PIN_4); // OK LED ON
            }
            else
            {
                timerRunning = 0;
                stableCounter = 0;
                faultState = 1;

                GPIO_WriteHigh(GPIOD, GPIO_PIN_3); // Fault LED ON
                GPIO_WriteLow(GPIOB, GPIO_PIN_4);  // OK LED OFF
                GPIO_WriteLow(GPIOD, GPIO_PIN_4);  // Relay OFF
            }

            /* Reset */
            sumY = sumB = 0;
            count = 0;
        }
    }
}

/* ================= CLOCK ================= */

void CLK_Config(void)
{
    CLK_HSIPrescalerConfig(CLK_PRESCALER_HSIDIV1);
}

/* ================= GPIO ================= */

void GPIO_Config(void)
{
    /* ADC Inputs */
    GPIO_Init(GPIOC, GPIO_PIN_2, GPIO_MODE_IN_FL_NO_IT); // Y phase
    GPIO_Init(GPIOC, GPIO_PIN_3, GPIO_MODE_IN_FL_NO_IT); // B phase

    /* Outputs */
    GPIO_Init(GPIOD, GPIO_PIN_3, GPIO_MODE_OUT_PP_LOW_FAST); // Fault LED
    GPIO_Init(GPIOB, GPIO_PIN_4, GPIO_MODE_OUT_PP_LOW_FAST); // OK LED
    GPIO_Init(GPIOD, GPIO_PIN_4, GPIO_MODE_OUT_PP_LOW_FAST); // Relay

    GPIO_Init(GPIOC, GPIO_PIN_7, GPIO_MODE_OUT_PP_LOW_FAST);
    GPIO_Init(GPIOC, GPIO_PIN_6, GPIO_MODE_OUT_PP_LOW_FAST);

    GPIO_WriteHigh(GPIOC, GPIO_PIN_7);
    GPIO_WriteLow(GPIOC, GPIO_PIN_6);
}

/* ================= TIM4 (1ms Timer) ================= */

void TIM4_Config(void)
{
    TIM4_TimeBaseInit(TIM4_PRESCALER_128, 125);
    TIM4_ITConfig(TIM4_IT_UPDATE, ENABLE);
    TIM4_Cmd(ENABLE);
}

/* ================= TIM2 (ADC Trigger Timer) ================= */

void TIM2_Config(void)
{
    TIM2_TimeBaseInit(TIM2_PRESCALER_1, 7999);  // 500us period
    TIM2_Cmd(ENABLE);
}

/* ================= UART1 ================= */
void UART1_Config(void)
{
    UART1_DeInit();
    UART1_Init((uint32_t)9600, UART1_WORDLENGTH_8D,
               UART1_STOPBITS_1, UART1_PARITY_NO,
               UART1_SYNCMODE_CLOCK_DISABLE, UART1_MODE_TXRX_ENABLE);
}

void UART1_SendChar(char c)
{
    UART1_SendData8((uint8_t)c);
    while (UART1_GetFlagStatus(UART1_FLAG_TXE) == RESET);
}

void UART1_SendString(const char *s)
{
    while(*s)
    {
        UART1_SendChar(*s++);
    }
}

void UART1_SendDec(uint16_t v)
{
    char buf[6] = {0};
    int idx = 5;
    if (v == 0)
    {
        UART1_SendChar('0');
        return;
    }
    while (v > 0 && idx > 0)
    {
        buf[--idx] = '0' + (v % 10);
        v /= 10;
    }
    for (; idx < 5; idx++)
        UART1_SendChar(buf[idx]);
}

void UART1_SendHex16(uint16_t v)
{
    const char hex[] = "0123456789ABCDEF";
    for(int i = 3; i >= 0; i--)
    {
        uint8_t d = (v >> (i*4)) & 0xF;
        UART1_SendData8(hex[d]);
        while (UART1_GetFlagStatus(UART1_FLAG_TXE) == RESET);
    }
}

/* ================= ADC CALIBRATION ================= */
void ADC_Calibration(void)
{
    ADC1_DeInit();

    ADC1_Init(
        ADC1_CONVERSIONMODE_CONTINUOUS,
        ADC1_CHANNEL_2,
        ADC1_PRESSEL_FCPU_D2,
        ADC1_EXTTRIG_GPIO,
        DISABLE,
        ADC1_ALIGN_RIGHT,
        ADC1_SCHMITTTRIG_ALL,
        DISABLE
    );

    ADC1_Cmd(ENABLE);

    /* ===== OFFSET CALIBRATION ===== */
    uint32_t offset_sum = 0;
    for(int i = 0; i < 100; i++)
    {
        ADC1_StartConversion();
        while(!ADC1_GetFlagStatus(ADC1_FLAG_EOC));
        offset_sum += ADC1_GetConversionValue();
    }
    OFFSET = offset_sum / 100;

    ADC1_Cmd(DISABLE);
}

/* ================= ADC ================= */
void ADC_Config(void)
{
    ADC1_DeInit();

    ADC1_Init(
        ADC1_CONVERSIONMODE_SINGLE,
        ADC1_CHANNEL_2,
        ADC1_PRESSEL_FCPU_D2,
        ADC1_EXTTRIG_TIM,
        ENABLE,
        ADC1_ALIGN_RIGHT,
        ADC1_SCHMITTTRIG_ALL,
        DISABLE
    );

    ADC1_ITConfig(ADC1_IT_EOC, ENABLE);
    ADC1_Cmd(ENABLE);
}

/* ================= ADC INTERRUPT ================= */

INTERRUPT_HANDLER(ADC1_IRQHandler, 22)
{
    uint16_t val = ADC1_GetConversionValue();

    int16_t centered = val - OFFSET;
    int32_t temp = (int32_t)centered;
    uint32_t square = (uint32_t)(temp * temp);

    if(ch_index == 0)
    {
        sumY += square;

        // Switch to B phase (CH3)
        ADC1_ConversionConfig(ADC1_CONVERSIONMODE_SINGLE,
                              ADC1_CHANNEL_3,
                              ADC1_ALIGN_RIGHT);
    }
    else
    {
        sumB += square;
        count++;

        // Switch back to Y phase (CH2)
        ADC1_ConversionConfig(ADC1_CONVERSIONMODE_SINGLE,
                              ADC1_CHANNEL_2,
                              ADC1_ALIGN_RIGHT);
    }

    if ((count % 50) == 0)
    {
        UART1_SendString("ADC=");
        UART1_SendDec(val);
        UART1_SendString(" ch=");
        UART1_SendDec((uint16_t)ch_index);
        UART1_SendString(" cnt=");
        UART1_SendDec(count);
        UART1_SendString("\r\n");
    }

    ch_index ^= 1;  // toggle 0 ↔ 1

    ADC1_ClearITPendingBit(ADC1_IT_EOC);
}
/* ================= TIMER INTERRUPT ================= */

INTERRUPT_HANDLER(TIM4_UPD_OVF_IRQHandler, 23)
{
    TIM4_ClearITPendingBit(TIM4_IT_UPDATE);

    if (timerRunning)
    {
        stableCounter++;

        if (stableCounter >= 300000) // ~5 min
        {
            faultState = 0;

            GPIO_WriteLow(GPIOD, GPIO_PIN_3);  // Fault OFF
            GPIO_WriteHigh(GPIOB, GPIO_PIN_4); // OK ON
            GPIO_WriteHigh(GPIOD, GPIO_PIN_4); // Relay ON

            timerRunning = 0;
        }
    }
}

/* ================= INTEGER SQRT ================= */

uint16_t isqrt(uint32_t num)
{
    uint32_t res = 0;
    uint32_t bit = 1UL << 30;

    while(bit > num) bit >>= 2;

    while(bit != 0)
    {
        if(num >= res + bit)
        {
            num -= res + bit;
            res = (res >> 1) + bit;
        }
        else
        {
            res >>= 1;
        }
        bit >>= 2;
    }
    return (uint16_t)res;
}
#include "stm8s.h"
#define buffer_size 200
// #include "stm8s_itc.h"

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
#define PUTCHAR_PROTOTYPE int putchar(int c)
#define GETCHAR_PROTOTYPE int getchar(void)
volatile int16_t adcBuffer[buffer_size];
volatile uint16_t index = 0;
uint16_t rmsY = 0, rmsB = 0;
volatile uint16_t sum_of_rms_value = 0;
volatile bool motorOn = 0;
static void UART1_SendString(const char *s)
{
    while (*s)
    {
        UART1_SendData8((uint8_t)*s++);
        while (UART1_GetFlagStatus(UART1_FLAG_TXE) == RESET)
            ;
    }
}

static void UART1_SendU16(uint16_t value)
{
    char buf[6];
    int pos = 0;
    if (value == 0)
    {
        UART1_SendData8('0');
        while (UART1_GetFlagStatus(UART1_FLAG_TXE) == RESET)
            ;
        return;
    }
    while (value > 0 && pos < 5)
    {
        buf[pos++] = '0' + (value % 10);
        value /= 10;
    }
    while (pos--)
    {
        UART1_SendData8((uint8_t)buf[pos]);
        while (UART1_GetFlagStatus(UART1_FLAG_TXE) == RESET)
            ;
    }
}

static void UART1_SendU32(uint32_t value)
{
    char buf[11];
    int pos = 0;
    if (value == 0)
    {
        UART1_SendData8('0');
        while (UART1_GetFlagStatus(UART1_FLAG_TXE) == RESET)
            ;
        return;
    }
    while (value > 0 && pos < 10)
    {
        buf[pos++] = '0' + (value % 10);
        value /= 10;
    }
    while (pos--)
    {
        UART1_SendData8((uint8_t)buf[pos]);
        while (UART1_GetFlagStatus(UART1_FLAG_TXE) == RESET)
            ;
    }
}

/* Private macro -------------------------------------------------------------*/
/* Some chips have UART1, but other chips only have UART2 and not UART1.
 * We want this example to work on both types of chips, so we
 * macro-define all the correct SPL functions to the default UART of the device.
 *
 * UART1 devices: STM8S208, STM8S207, STM8S007, STM8S103, STM8S003, STM8S001, STM8S903
 * STM8AF52Ax, STM8AF62Ax
 * UART2 devices (which do not have UART1): STM8S105, STM8S005, STM8AF626x
 *
 * For the TX and RX pins, see chip datasheet.
 * For STM8S103 devices, this is e.g. TX=PD5, RX=PD6.
 */

/* ================= CONFIG ================= */

#define SAMPLES 200          // Samples per measurement period
#define AC_FREQ 50           // AC frequency in Hz (50 or 60)
#define SAMPLE_RATE 1000     // Samples per second per channel (Hz)
#define CYCLES_TO_MEASURE 5 // Number of AC cycles to measure

// Voltage scaling in 0.1V units: 5V * 100 (gain) = 500
#define ADC_VOLTAGE_SCALE 500
#define ADC_MAX 1023
// volatile uint32_t us500Tick = 0;   // increments every 500us

// Calculate samples needed: cycles * samples_per_cycle * 2_channels
#define TOTAL_SAMPLES (CYCLES_TO_MEASURE * (SAMPLE_RATE / AC_FREQ) * 2)

#define AUTO_TIMER_MIN 1 // Auto timer duration in minutes

/* ================= GLOBALS ================= */
// volatile uint16_t count = 0;
volatile uint8_t ch_index = 0;

volatile uint32_t adc_squar_sum = 0;
volatile uint32_t adc_squar_sum_count = 0;

#define ADC_THRESHOLD 290 // adjust experimentally

/* ================= GLOBALS ================= */

/* Timer */
volatile uint32_t stableCounter = 0;
volatile uint8_t lineFaultActive = 0;
volatile uint16_t lineFaultMs = 0;
volatile bool timerRunning = 0; // set 1 for testing, will be set to 0 after stableCounter reaches threshold

/* ================= FUNCTION PROTOTYPES ================= */

void CLK_Config(void);
void GPIO_Config(void);
void UART1_Config(void);
void ADC_Config(void);
// void ADC_Calibration(void);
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
    TIM2_Config();
    // ADC_Calibration();
    ADC_Config();

    enableInterrupts();
    UART1_SendString("ASMOTOR init\r\n");

    /* ================= MAIN LOOP OPTIMIZED ================= */
    while (1)
    {

        /* ================= BUFFER FULL ================= */

        if (index >= buffer_size)
        {
            TIM2_Cmd(DISABLE);
            uint16_t local_index;
            local_index = index;
            /* Reset immediately for next sampling */
            /* RMS calculation */
            if (adc_squar_sum_count >= CYCLES_TO_MEASURE-1)
            {
                if (ch_index == 0)
                {
                    ADC1_ConversionConfig(
                        ADC1_CONVERSIONMODE_SINGLE,
                        ADC1_CHANNEL_3,
                        ADC1_ALIGN_RIGHT);
                }
                else
                {
                    ADC1_ConversionConfig(
                        ADC1_CONVERSIONMODE_SINGLE,
                        ADC1_CHANNEL_2,
                        ADC1_ALIGN_RIGHT);
                }               
            }
            TIM2_Cmd(ENABLE);
            index = 0;
            uint32_t local_sum = 0;
            for (uint16_t i = 0; i < buffer_size; i++)
            {
                uint32_t sample = adcBuffer[i];
                local_sum += ((int32_t)sample * (int32_t)sample);
            }
            uint16_t rms_value;
            rms_value =
                (uint16_t)((1500UL * isqrt(local_sum / buffer_size)) / 1000UL);

            sum_of_rms_value += rms_value;
            adc_squar_sum_count++;
        }

        /* ================= CYCLE COMPLETE ================= */

        if (adc_squar_sum_count >= CYCLES_TO_MEASURE)
        {
            static uint8_t faultTriggerCount = 0;
            uint16_t avg_rms;

            avg_rms = sum_of_rms_value / CYCLES_TO_MEASURE;

            /* Save current channel RMS */
            if (ch_index == 0)
            {
                ch_index = 1;
                rmsY = avg_rms;
            }
            else
            {   
                ch_index = 0;
                rmsB = avg_rms;
            }

            /* Reset accumulators */
            sum_of_rms_value = 0;
            adc_squar_sum_count = 0;

            /* Debug print */
            UART1_SendString("Average RMS value: ");
            UART1_SendU16(rmsY);
            UART1_SendString(", ");
            UART1_SendU16(rmsB);
            UART1_SendString("\r\n");

            /* ================= FAULT LOGIC ================= */

            if ((rmsY > ADC_THRESHOLD) &&
                (rmsB > ADC_THRESHOLD))
            {
                /* Voltage healthy */

                lineFaultActive = 0;
                lineFaultMs = 0;

                if (!timerRunning && !stableCounter)
                {
                    timerRunning = 1;
                    stableCounter = 0;
                }

                GPIO_WriteLow(GPIOC, GPIO_PIN_3);   // Fault LED OFF
            }
            else
            {
                GPIO_WriteHigh(GPIOC, GPIO_PIN_3);  // Fault LED ON
                

                if (motorOn)
                {
                    lineFaultActive = 1;
                }else{
                    
                    /* Voltage fault */
                    timerRunning = 0;
                    stableCounter = 0;
                    GPIO_WriteLow(GPIOD, GPIO_PIN_3); // OK LED ON
                }
            }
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
        GPIO_Init(GPIOD, GPIO_PIN_2, GPIO_MODE_IN_FL_NO_IT); // B phase - AIN3
        GPIO_Init(GPIOC, GPIO_PIN_4, GPIO_MODE_IN_FL_NO_IT); // Y phase - AIN2

        /* Outputs */
        GPIO_Init(GPIOC, GPIO_PIN_3, GPIO_MODE_OUT_PP_LOW_FAST); // Fault LED
        GPIO_Init(GPIOD, GPIO_PIN_3, GPIO_MODE_OUT_PP_LOW_FAST); // OK LED
        GPIO_Init(GPIOD, GPIO_PIN_4, GPIO_MODE_OUT_PP_LOW_FAST); // Relay
        GPIO_WriteLow(GPIOD, GPIO_PIN_4);   // Relay OFF

        // GPIO_Init(GPIOD, GPIO_PIN_3, GPIO_MODE_OUT_PP_LOW_FAST); // Debug LED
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

        TIM2_TimeBaseInit(TIM2_PRESCALER_16, 99); // 125 µs
        TIM2_ITConfig(TIM2_IT_UPDATE, ENABLE);
        TIM2_Cmd(ENABLE);
    }

    INTERRUPT_HANDLER(TIM2_UPD_OVF_BRK_IRQHandler, 13)
    {
        TIM2_ClearITPendingBit(TIM2_IT_UPDATE);
        ADC1_StartConversion();
    }

    /* ================= UART1 ================= */
    void UART1_Config(void)
    {
        UART1_DeInit();
        UART1_Init((uint32_t)115200, UART1_WORDLENGTH_8D, UART1_STOPBITS_1, UART1_PARITY_NO,
                   UART1_SYNCMODE_CLOCK_DISABLE, UART1_MODE_TXRX_ENABLE);
    }

    void UART1_SendChar(char c)
    {
        UART1_SendData8((uint8_t)c);
        while (UART1_GetFlagStatus(UART1_FLAG_TXE) == RESET)
            ;
    }

    /* ================= ADC ================= */
    void ADC_Config(void)
    {
        ADC1_DeInit();

        ADC1_Init(
            ADC1_CONVERSIONMODE_SINGLE, // IMPORTANT: single for channel switching
            ADC1_CHANNEL_2,             // Start with Y (PC2)
            ADC1_PRESSEL_FCPU_D18,
            ADC1_EXTTRIG_GPIO,
            DISABLE,
            ADC1_ALIGN_RIGHT,
            ADC1_SCHMITTTRIG_CHANNEL2,
            DISABLE);

        ADC1_ITConfig(ADC1_IT_EOCIE, ENABLE);
        ADC1_Cmd(ENABLE);
    }

    /* ===== ADC INTERRUPT (defined in same file) ===== */
    void ADC1_IRQHandler(void) __interrupt(22)
    {
        uint16_t adc = ADC1_GetConversionValue();
        if (index < buffer_size)
        {
            int16_t centered = (int16_t)adc - 512;
            adcBuffer[index++] = centered;
        }
        ADC1_ClearITPendingBit(ADC1_IT_EOC);
    }
    /* ================= TIMER INTERRUPT ================= */

    INTERRUPT_HANDLER(TIM4_UPD_OVF_IRQHandler, 23)
    {
        TIM4_ClearITPendingBit(TIM4_IT_UPDATE);

        if (timerRunning)
        {
            stableCounter++;

            if (stableCounter % 500 == 0)
            {
                GPIO_WriteReverse(GPIOD, GPIO_PIN_3); // Debug toggle every second
            }

            if (stableCounter >= (5000)) // ~5 min
            {

                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                          ("Auto Timer out is completed. motor is starting.\r\n");
                GPIO_WriteHigh(GPIOD, GPIO_PIN_4); // Relay ON
                GPIO_WriteHigh(GPIOD, GPIO_PIN_3); // OK LED ON
                motorOn = 1;
                timerRunning = 0;
            }
        }
       /* ================= MOTOR FAULT TIMER ================= */

        if(lineFaultActive)
        {
            lineFaultMs++;

            /* 2 seconds fault delay */
            if(lineFaultMs >= 1000)
            {
                UART1_SendString("Line fault detected. Motor OFF\r\n");

                GPIO_WriteLow(GPIOD, GPIO_PIN_4);   // Relay OFF
                GPIO_WriteLow(GPIOD, GPIO_PIN_3);   // OK LED OFF

                motorOn = 0;
                /* Voltage fault */
                timerRunning = 0;
                stableCounter = 0;
                lineFaultActive = 0;
                lineFaultMs = 0;
            }
        }
        else
        {
            lineFaultMs = 0;
        }
    }


    /* ================= INTEGER SQRT ================= */

    uint16_t isqrt(uint32_t num)
    {
        uint32_t res = 0;
        uint32_t bit = 1UL << 30;

        while (bit > num)
            bit >>= 2;

        while (bit != 0)
        {
            if (num >= res + bit)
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

    /**
     * @brief Retargets the C library printf function to the UART.
     * @param c Character to send
     * @retval char Character sent
     */
    PUTCHAR_PROTOTYPE
    {
        UART1_SendData8((uint8_t)c);
        while (UART1_GetFlagStatus(UART1_FLAG_TXE) == RESET)
            ;
        return c;
    }

    GETCHAR_PROTOTYPE
    {
        while (UART1_GetFlagStatus(UART1_FLAG_RXNE) == RESET)
            ;
        return UART1_ReceiveData8();
    }

#ifdef USE_FULL_ASSERT

    /**
     * @brief  Reports the name of the source file and the source line number
     *   where the assert_param error has occurred.
     * @param file: pointer to the source file name
     * @param line: assert_param error line source number
     * @retval None
     */
    void assert_failed(uint8_t *file, uint32_t line)
    {
        /* User can add his own implementation to report the file name and line number,
           ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
        (void)file;
        (void)line;
        /* Infinite loop */
        while (1)
        {
        }
    }
#endif

    /**
     * @}
     */

    /************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/

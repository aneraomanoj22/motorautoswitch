#include "stm8s.h"
// #include "stm8s_itc.h"

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
#define PUTCHAR_PROTOTYPE int putchar(int c)
#define GETCHAR_PROTOTYPE int getchar(void)

static void UART1_SendString(const char *s)
{
    while (*s) {
        UART1_SendData8((uint8_t)*s++);
        while (UART1_GetFlagStatus(UART1_FLAG_TXE) == RESET);
    }
}

static void UART1_SendU16(uint16_t value)
{
    char buf[6];
    int pos = 0;
    if (value == 0) {
        UART1_SendData8('0');
        while (UART1_GetFlagStatus(UART1_FLAG_TXE) == RESET);
        return;
    }
    while (value > 0 && pos < 5) {
        buf[pos++] = '0' + (value % 10);
        value /= 10;
    }
    while (pos--) {
        UART1_SendData8((uint8_t)buf[pos]);
        while (UART1_GetFlagStatus(UART1_FLAG_TXE) == RESET);
    }
}

static void UART1_SendU32(uint32_t value)
{
    char buf[11];
    int pos = 0;
    if (value == 0) {
        UART1_SendData8('0');
        while (UART1_GetFlagStatus(UART1_FLAG_TXE) == RESET);
        return;
    }
    while (value > 0 && pos < 10) {
        buf[pos++] = '0' + (value % 10);
        value /= 10;
    }
    while (pos--) {
        UART1_SendData8((uint8_t)buf[pos]);
        while (UART1_GetFlagStatus(UART1_FLAG_TXE) == RESET);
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
volatile uint32_t tim4_irq_count = 0;
volatile uint8_t tim2_triggered = 0;
uint8_t timerRunning = 1;  // set 1 for testing, will be set to 0 after stableCounter reaches threshold
uint8_t faultState = 1;

/* ================= FUNCTION PROTOTYPES ================= */

void CLK_Config(void);
void GPIO_Config(void);
void UART1_Config(void);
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
    TIM2_Config();
    // ADC_Calibration();
    ADC_Config();

    enableInterrupts();
    UART1_SendString("ASMOTOR init\r\n");

    while(1)
    {

        // this is common code that runs in main loop, can be used for testing or other purposes
        // if (tim2_triggered)
        // {
        //     tim2_triggered = 0;
        //     UART1_SendString("TIM2 IRQ count=");
        // }

        if(count >= TOTAL_SAMPLES)
        {

            disableInterrupts();

            uint16_t localCount = count;
            uint32_t localSumY = sumY;
            uint32_t localSumB = sumB;

            count = 0;
            sumY = 0;
            sumB = 0;

            enableInterrupts();

            uint32_t meanY = localSumY / (localCount / 2);
            uint32_t meanB = localSumB / (localCount / 2);

            UART1_SendString("Samples: ");
            UART1_SendU16(localCount);
            UART1_SendString("\t");

            rmsY = isqrt(meanY);
            rmsB = isqrt(meanB);

            uint32_t voltageY10 = ((uint32_t)rmsY * ADC_VOLTAGE_SCALE) / ADC_MAX; // 0.1V units
            uint32_t voltageB10 = ((uint32_t)rmsB * ADC_VOLTAGE_SCALE) / ADC_MAX; // 0.1V units

            UART1_SendString("Y: ");
            UART1_SendU32(voltageY10);
            UART1_SendString(" (0.1V) ");
            UART1_SendString("B: ");
            UART1_SendU32(voltageB10);
            UART1_SendString(" (0.1V) count: ");
            UART1_SendU16(count);
            UART1_SendString("\r\n");

            /* ===== FAULT LOGIC ===== */
            if ((voltageY10 > VOLT_THRESHOLD) && (voltageB10 > VOLT_THRESHOLD))
            {
                if (!timerRunning)
                {
                    timerRunning = 1;
                    stableCounter = 0;
                }

                GPIO_WriteLow(GPIOC, GPIO_PIN_3);  // Fault LED OFF
                GPIO_WriteHigh(GPIOB, GPIO_PIN_4); // OK LED ON
            }
            else
            {
                timerRunning = 0;
                stableCounter = 0;
                faultState = 1;

                GPIO_WriteHigh(GPIOC, GPIO_PIN_3); // Fault LED ON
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
    GPIO_Init(GPIOD, GPIO_PIN_2, GPIO_MODE_IN_FL_NO_IT); // B phase - AIN3
    GPIO_Init(GPIOC, GPIO_PIN_4, GPIO_MODE_IN_FL_NO_IT); // Y phase - AIN2

    /* Outputs */
    GPIO_Init(GPIOC, GPIO_PIN_3, GPIO_MODE_OUT_PP_LOW_FAST); // Fault LED
    GPIO_Init(GPIOB, GPIO_PIN_4, GPIO_MODE_OUT_PP_LOW_FAST); // OK LED
    GPIO_Init(GPIOB, GPIO_PIN_5, GPIO_MODE_OUT_PP_LOW_FAST); // Debug LED
    GPIO_Init(GPIOD, GPIO_PIN_4, GPIO_MODE_OUT_PP_LOW_FAST); // Relay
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
    TIM2_TimeBaseInit(TIM2_PRESCALER_16, 499);  // 500us period
    TIM2_ITConfig(TIM2_IT_UPDATE, ENABLE);
    TIM2_Cmd(ENABLE);
}

INTERRUPT_HANDLER(TIM2_UPD_OVF_BRK_IRQHandler, 13)
{
    TIM2_ClearITPendingBit(TIM2_IT_UPDATE);
    // tim2_triggered = 1; 
    // GPIO_WriteHigh(GPIOB, GPIO_PIN_5);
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
    while (UART1_GetFlagStatus(UART1_FLAG_TXE) == RESET);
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
        ADC1_CONVERSIONMODE_SINGLE,   // IMPORTANT: single for channel switching
        ADC1_CHANNEL_2,               // Start with Y (PC2)
        ADC1_PRESSEL_FCPU_D18,
        ADC1_EXTTRIG_GPIO,
        DISABLE,
        ADC1_ALIGN_RIGHT,
        ADC1_SCHMITTTRIG_CHANNEL2,
        DISABLE
    );

    ADC1_ITConfig(ADC1_IT_EOCIE, ENABLE);
    ADC1_Cmd(ENABLE);
}


/* ===== ADC INTERRUPT (defined in same file) ===== */
void ADC1_IRQHandler(void) __interrupt(22)
{
    uint16_t adc = ADC1_GetConversionValue();

    int32_t centered = (int32_t)adc - OFFSET;

    uint32_t square = (uint32_t)(centered * centered);

    if (ch_index == 0)
    {
        sumY += square;
        ch_index = 1;

        ADC1_ConversionConfig(ADC1_CONVERSIONMODE_SINGLE, ADC1_CHANNEL_3, ADC1_ALIGN_RIGHT);
    }
    else
    {
        sumB += square;
        ch_index = 0;

        ADC1_ConversionConfig(ADC1_CONVERSIONMODE_SINGLE, ADC1_CHANNEL_2, ADC1_ALIGN_RIGHT);
    }

    count++;

    /* Debug pulse (very fast toggle) */
    GPIO_WriteReverse(GPIOB, GPIO_PIN_5);

    ADC1_ClearITPendingBit(ADC1_IT_EOC);
}
/* ================= TIMER INTERRUPT ================= */

INTERRUPT_HANDLER(TIM4_UPD_OVF_IRQHandler, 23)
{
    TIM4_ClearITPendingBit(TIM4_IT_UPDATE);

    // below code is for testing timer interrupt, can be removed in final version
    // tim4_irq_count++;
    // if ((tim4_irq_count % 100) == 0) {
    //     UART1_SendString("TIM4 IRQ\r\n");
    // }
    // GPIO_WriteHigh(GPIOB, GPIO_PIN_5);

    if (timerRunning)
    {
        stableCounter++;

        if (stableCounter >= 1000) // ~5 min
        {
            faultState = 0;

            UART1_SendString("Auto Timer out is completed. motor is starting.\r\n");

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

/**
  * @brief Retargets the C library printf function to the UART.
  * @param c Character to send
  * @retval char Character sent
  */
PUTCHAR_PROTOTYPE
{
    UART1_SendData8((uint8_t)c);
    while (UART1_GetFlagStatus(UART1_FLAG_TXE) == RESET);
    return c;
}

GETCHAR_PROTOTYPE
{
    while (UART1_GetFlagStatus(UART1_FLAG_RXNE) == RESET);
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
void assert_failed(uint8_t* file, uint32_t line)
{ 
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  (void) file;
  (void) line;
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

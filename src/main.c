#include "stm8s.h"
// #include "stm8s_itc.h"

/* Private define ------------------------------------------------------------*/
#define PUTCHAR_PROTOTYPE int putchar(int c)
#define GETCHAR_PROTOTYPE int getchar(void)

/* ================= CONFIG ================= */

#define RMS_BLOCK_SAMPLES 200U
#define CYCLES_TO_MEASURE 5U
#define ADC_MIDPOINT 512
#define LINE_RMS_MIN_ON 400U  // adjust experimentally
#define LINE_RMS_MIN_OFF 300U // hysteresis release threshold
#define LINE_RMS_MAX 650U     // adjust experimentally
#define IMBALANCE_LIMIT_PCT 20U
#define BAD_PAIR_LIMIT 3U
#define GOOD_PAIR_LIMIT 2U
#define MOTOR_START_DELAY_MS 5000UL
#define LINE_FAULT_DELAY_MS 1000U

/* ================= GLOBALS ================= */

uint16_t rmsRY = 0, rmsYB = 0;
uint16_t rmsRYHistory[3] = {0, 0, 0};
uint16_t rmsYBHistory[3] = {0, 0, 0};
uint8_t rmsRYHistoryCount = 0;
uint8_t rmsYBHistoryCount = 0;
volatile bool motorOn = 0;
volatile uint8_t ch_index = 0;

volatile uint32_t adc_square_sum = 0;
volatile uint16_t adc_sample_count = 0;
volatile uint32_t rmsBlockSum = 0;
volatile uint8_t rmsBlockReady = 0;
volatile uint8_t discardNextSample = 1;

volatile uint16_t sum_of_rms_value = 0;
volatile uint8_t adc_squar_sum_count = 0;
volatile uint8_t ryFresh = 0;
volatile uint8_t ybFresh = 0;

/* Timer */
volatile uint32_t stableCounter = 0;
volatile uint8_t lineFaultActive = 0;
volatile uint16_t lineFaultMs = 0;
volatile bool timerRunning = 0;
volatile uint8_t motorStartMessagePending = 0;
volatile uint8_t motorFaultMessagePending = 0;
volatile uint8_t motorFaultLatched = 0;
volatile uint8_t lineHealthy = 0;
volatile uint8_t badPairCount = 0;
volatile uint8_t goodPairCount = 0;

/* ================= FUNCTION PROTOTYPES ================= */

void CLK_Config(void);
void GPIO_Config(void);
void UART1_Config(void);
void ADC_Config(void);
void TIM4_Config(void);
void TIM2_Config(void);
uint16_t isqrt(uint32_t num);
static void UART1_SendString(const char *s);
static void UART1_SendU16(uint16_t value);
static void UART1_ServiceMessages(void);
static void ADC_SelectChannel(uint8_t phaseIndex);
static uint16_t Median3(uint16_t a, uint16_t b, uint16_t c);
static uint16_t FilterLineRms(uint16_t *history, uint8_t *count, uint16_t value);
static uint8_t IsLinePairHealthy(void);
static void ProcessPhaseLogic(void);

/* ================= UART HELPERS ================= */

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

static void UART1_ServiceMessages(void)
{
    if (motorStartMessagePending)
    {
        disableInterrupts();
        motorStartMessagePending = 0;
        enableInterrupts();
        UART1_SendString("Auto timer completed. Motor starting.\r\n");
    }

    if (motorFaultMessagePending)
    {
        disableInterrupts();
        motorFaultMessagePending = 0;
        enableInterrupts();
        UART1_SendString("Line fault detected. Motor OFF\r\n");
    }
}

static void ADC_SelectChannel(uint8_t phaseIndex)
{
    ADC1_ConversionConfig(
        ADC1_CONVERSIONMODE_SINGLE,
        phaseIndex == 0 ? ADC1_CHANNEL_2 : ADC1_CHANNEL_3,
        ADC1_ALIGN_RIGHT);
    discardNextSample = 1;
}


static uint16_t Median3(uint16_t a, uint16_t b, uint16_t c)
{
    if (a > b)
    {
        uint16_t t = a;
        a = b;
        b = t;
    }
    if (b > c)
    {
        uint16_t t = b;
        b = c;
        c = t;
    }
    if (a > b)
    {
        b = a;
    }
    return b;
}

static uint16_t FilterLineRms(uint16_t *history, uint8_t *count, uint16_t value)
{
    history[0] = history[1];
    history[1] = history[2];
    history[2] = value;

    if (*count < 3U)
    {
        (*count)++;
        return value;
    }

    return Median3(history[0], history[1], history[2]);
}
static uint8_t IsLinePairHealthy(void)
{
    uint16_t min_rms = lineHealthy ? LINE_RMS_MIN_OFF : LINE_RMS_MIN_ON;
    uint16_t avg;
    uint16_t diff;

    if ((rmsRY < min_rms) || (rmsYB < min_rms) ||
        (rmsRY > LINE_RMS_MAX) || (rmsYB > LINE_RMS_MAX))
    {
        return 0;
    }

    avg = (uint16_t)(((uint32_t)rmsRY + (uint32_t)rmsYB) / 2U);
    if (avg == 0)
    {
        return 0;
    }

    diff = rmsRY > rmsYB ? (rmsRY - rmsYB) : (rmsYB - rmsRY);
    return ((uint32_t)diff * 100UL) <= ((uint32_t)avg * IMBALANCE_LIMIT_PCT);
}

static void ProcessPhaseLogic(void)
{
    uint8_t measuredHealthy = IsLinePairHealthy();

    if (measuredHealthy)
    {
        badPairCount = 0;
        if (goodPairCount < GOOD_PAIR_LIMIT)
        {
            goodPairCount++;
        }
        if (goodPairCount >= GOOD_PAIR_LIMIT)
        {
            lineHealthy = 1;
        }
    }
    else
    {
        goodPairCount = 0;
        if (badPairCount < BAD_PAIR_LIMIT)
        {
            badPairCount++;
        }
        if (badPairCount >= BAD_PAIR_LIMIT)
        {
            lineHealthy = 0;
        }
    }

    if (lineHealthy)
    {
        disableInterrupts();
        lineFaultActive = 0;
        lineFaultMs = 0;
        motorFaultLatched = 0;

        if (!timerRunning && !stableCounter && !motorOn)
        {
            timerRunning = 1;
        }
        enableInterrupts();

        GPIO_WriteLow(GPIOC, GPIO_PIN_3); // Fault LED OFF
    }
    else
    {
        GPIO_WriteHigh(GPIOC, GPIO_PIN_3); // Fault LED ON

        disableInterrupts();
        if (motorOn && !motorFaultLatched)
        {
            lineFaultActive = 1;
            enableInterrupts();
        }
        else
        {
            lineFaultActive = 0;
            lineFaultMs = 0;
            timerRunning = 0;
            stableCounter = 0;
            enableInterrupts();
            GPIO_WriteLow(GPIOD, GPIO_PIN_3); // OK LED OFF
        }
    }
}
/* ================= MAIN ================= */

void main(void)
{
    CLK_Config();
    GPIO_Config();
    UART1_Config();
    TIM4_Config();
    ADC_Config();
    TIM2_Config();

    enableInterrupts();
    UART1_SendString("ASMOTOR init\r\n");

    while (1)
    {
        uint32_t local_sum;
        uint16_t rms_value;

        UART1_ServiceMessages();

        if (!rmsBlockReady)
        {
            continue;
        }

        disableInterrupts();
        local_sum = rmsBlockSum;
        rmsBlockReady = 0;
        enableInterrupts();

        rms_value = (uint16_t)((1500UL * isqrt(local_sum / RMS_BLOCK_SAMPLES)) / 1000UL);
        sum_of_rms_value += rms_value;
        adc_squar_sum_count++;

        if (adc_squar_sum_count >= CYCLES_TO_MEASURE)
        {
            uint16_t avg_rms = sum_of_rms_value / CYCLES_TO_MEASURE;

            if (ch_index == 0)
            {
                rmsRY = FilterLineRms(rmsRYHistory, &rmsRYHistoryCount, avg_rms);
                ryFresh = 1;
                ch_index = 1;
            }
            else
            {
                rmsYB = FilterLineRms(rmsYBHistory, &rmsYBHistoryCount, avg_rms);
                ybFresh = 1;
                ch_index = 0;
            }

            sum_of_rms_value = 0;
            adc_squar_sum_count = 0;
            ADC_SelectChannel(ch_index);

            UART1_SendString("Line RMS RY,YB: ");
            UART1_SendU16(rmsRY);
            UART1_SendString(", ");
            UART1_SendU16(rmsYB);
            UART1_SendString("\r\n");

            if (ryFresh && ybFresh)
            {
                ryFresh = 0;
                ybFresh = 0;
                ProcessPhaseLogic();
            }
        }

        TIM2_Cmd(ENABLE);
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
    GPIO_WriteLow(GPIOD, GPIO_PIN_4);                       // Relay OFF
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
    TIM2_TimeBaseInit(TIM2_PRESCALER_16, 99); // 125 us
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
        ADC1_CONVERSIONMODE_SINGLE,
        ADC1_CHANNEL_2,
        ADC1_PRESSEL_FCPU_D18,
        ADC1_EXTTRIG_GPIO,
        DISABLE,
        ADC1_ALIGN_RIGHT,
        ADC1_SCHMITTTRIG_CHANNEL2,
        DISABLE);

    ADC1_ITConfig(ADC1_IT_EOCIE, ENABLE);
    ADC1_Cmd(ENABLE);
}

void ADC1_IRQHandler(void) __interrupt(22)
{
    uint16_t adc = ADC1_GetConversionValue();

    if (!rmsBlockReady)
    {
        int16_t centered = (int16_t)adc - ADC_MIDPOINT;

        if (discardNextSample)
        {
            discardNextSample = 0;
        }
        else
        {
            adc_square_sum += ((int32_t)centered * (int32_t)centered);
            adc_sample_count++;

            if (adc_sample_count >= RMS_BLOCK_SAMPLES)
            {
                rmsBlockSum = adc_square_sum;
                adc_square_sum = 0;
                adc_sample_count = 0;
                rmsBlockReady = 1;
                TIM2_Cmd(DISABLE);
            }
        }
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
            GPIO_WriteReverse(GPIOD, GPIO_PIN_3);
        }

        if (stableCounter >= MOTOR_START_DELAY_MS)
        {
            GPIO_WriteHigh(GPIOD, GPIO_PIN_4); // Relay ON
            GPIO_WriteHigh(GPIOD, GPIO_PIN_3); // OK LED ON
            motorOn = 1;
            timerRunning = 0;
            motorStartMessagePending = 1;
        }
    }

    if (lineFaultActive)
    {
        lineFaultMs++;

        if (lineFaultMs >= LINE_FAULT_DELAY_MS)
        {
            GPIO_WriteLow(GPIOD, GPIO_PIN_4); // Relay OFF
            GPIO_WriteLow(GPIOD, GPIO_PIN_3); // OK LED OFF

            motorOn = 0;
            timerRunning = 0;
            stableCounter = 0;
            lineFaultActive = 0;
            lineFaultMs = 0;
            motorFaultLatched = 1;
            motorFaultMessagePending = 1;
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
 * @param line: assert_param error line number
 * @retval None
 */
void assert_failed(uint8_t *file, uint32_t line)
{
    (void)file;
    (void)line;
    while (1)
    {
    }
}
#endif

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/


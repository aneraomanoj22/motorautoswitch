#include "stm8s.h"

typedef void (*interrupt_handler_t)(void);

/* Default handler */
void NonHandledInterrupt(void) __interrupt(0)
{
    while (1);
}

/* Declare ISR from main.c */
extern void ADC1_IRQHandler(void);

struct interrupt_vector {
    uint8_t instruction;
    interrupt_handler_t handler;
};

/* Vector table at 0x8000 */
__at(0x8000)
const struct interrupt_vector _interrupt_vector[] = {
    {0x82, (interrupt_handler_t)0x0000},  // reset
    {0x82, NonHandledInterrupt}, // irq0
    {0x82, NonHandledInterrupt}, // irq1
    {0x82, NonHandledInterrupt}, // irq2
    {0x82, NonHandledInterrupt}, // irq3
    {0x82, NonHandledInterrupt}, // irq4
    {0x82, NonHandledInterrupt}, // irq5
    {0x82, NonHandledInterrupt}, // irq6
    {0x82, NonHandledInterrupt}, // irq7
    {0x82, NonHandledInterrupt}, // irq8
    {0x82, NonHandledInterrupt}, // irq9
    {0x82, NonHandledInterrupt}, // irq10
    {0x82, NonHandledInterrupt}, // irq11
    {0x82, NonHandledInterrupt}, // irq12
    {0x82, NonHandledInterrupt}, // irq13
    {0x82, NonHandledInterrupt}, // irq14
    {0x82, NonHandledInterrupt}, // irq15
    {0x82, NonHandledInterrupt}, // irq16
    {0x82, NonHandledInterrupt}, // irq17
    {0x82, NonHandledInterrupt}, // irq18
    {0x82, NonHandledInterrupt}, // irq19
    {0x82, NonHandledInterrupt}, // irq20
    {0x82, NonHandledInterrupt}, // irq21
    {0x82, ADC1_IRQHandler},     // irq22 → ADC
};
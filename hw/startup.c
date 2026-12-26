#include <stdint.h>
#include "sam4e8e.h"

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
int main(void);
void SysTick_Handler(void);
void UART1_Handler(void);
void Reset_Handler(void);

static void Default_Handler(void) { for (;;) { } }   /* watchdog resets us */

void TC0_Handler(void) __attribute__((weak, alias("Default_Handler")));
void TC3_Handler(void) __attribute__((weak, alias("Default_Handler")));

__attribute__((section(".vectors"), used))
static void (*const vectors[16 + 47])(void) = {
    [0] = (void (*)(void))&_estack,
    [1] = Reset_Handler,
    [2 ... 14] = Default_Handler,
    [15] = SysTick_Handler,
    [16 ... 16 + 20] = Default_Handler,
    [16 + 21] = TC0_Handler,
    [16 + 22 ... 16 + 23] = Default_Handler,
    [16 + 24] = TC3_Handler,
    [16 + 25 ... 16 + 44] = Default_Handler,
    [16 + 45] = UART1_Handler,
    [16 + 46] = Default_Handler,
};

void Reset_Handler(void)
{
    SCB->CPACR |= 0xFu << 20;            /* FPU on before any float code */
    __DSB(); __ISB();
    SCB->VTOR = (uint32_t)vectors;
    uint32_t *s = &_sidata, *d = &_sdata;
    while (d < &_edata) *d++ = *s++;
    for (d = &_sbss; d < &_ebss; ) *d++ = 0;
    main();
    for (;;) { }
}

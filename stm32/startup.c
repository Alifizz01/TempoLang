/* Bare-metal runner for Tempo on STM32F405/F407 (Cortex-M4), 16 MHz HSI, no HAL, no PLL, no GPIO, no debug pins touched. */
#include <stdint.h>
#ifndef TEMPO_TICKS
#define TEMPO_TICKS 60000
#endif
#define REG(a) (*(volatile uint32_t *)(a))
#define DEMCR REG(0xE000EDFCu)
#define DWT_CTRL REG(0xE0001000u)
#define CYCCNT REG(0xE0001004u)
#define SYST_CSR REG(0xE000E010u)
#define SYST_RVR REG(0xE000E014u)
#define SYST_CVR REG(0xE000E018u)

extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss, _estack;
extern volatile int64_t tick;
void tempo_tick(void);

volatile uint32_t tempo_last_cycles, tempo_max_cycles, tempo_over_1ms, tempo_done;

void SysTick_Handler(void) {
    if (tick >= TEMPO_TICKS) return;
    uint32_t t0 = CYCCNT;
    tempo_tick();
    uint32_t d = CYCCNT - t0;
    tempo_last_cycles = d;
    if (d > tempo_max_cycles) tempo_max_cycles = d;
    if (d > 16000) tempo_over_1ms++;
    if (tick >= TEMPO_TICKS) tempo_done = 0xD0FE;
}

int main(void) {
    DEMCR |= 1u << 24;                  /* TRCENA */
    CYCCNT = 0;
    DWT_CTRL |= 1u;                     /* CYCCNTENA */
    SYST_RVR = 16000 - 1;               /* 1 ms at 16 MHz */
    SYST_CVR = 0;
    SYST_CSR = 7;                       /* processor clock, interrupt, enable */
    for (;;) __asm volatile("wfi");
}

void Reset_Handler(void) {
    for (uint32_t *s = &_sidata, *d = &_sdata; d < &_edata;) *d++ = *s++;
    for (uint32_t *d = &_sbss; d < &_ebss;) *d++ = 0;
    main();
    for (;;);
}

static void Fault(void) { for (;;); }

__attribute__((section(".isr_vector"), used))
void (*const vectors[16])(void) = {
    (void (*)(void))&_estack, Reset_Handler,
    Fault, Fault, Fault, Fault, Fault,  /* NMI, HardFault, MemManage, BusFault, UsageFault */
    0, 0, 0, 0,
    Fault, Fault, 0, Fault,             /* SVC, DebugMon, -, PendSV */
    SysTick_Handler,
};

/* Bare-metal runner for Tempo on STM32F405/F407 (Cortex-M4), 16 MHz HSI, no HAL, no PLL. Pins are set up by build/tempo_io.c (only the script's own pins).
   -DTEMPO_TICKS=n stops the kernel after n ticks (scripts without I/O); without it the kernel never stops.
   -DTEMPO_TRACE adds a step-response trace of the first input. */
#include <stdint.h>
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
void io_init(void), io_read(void), io_write(void);

volatile uint32_t tempo_last_cycles, tempo_max_cycles, tempo_over_1ms, tempo_done;
#ifdef TEMPO_TRACE
float tempo_trace_value(void);
volatile float tempo_trace[256];
volatile uint32_t tempo_trace_arm, tempo_trace_n;   /* write a new arm value from the debugger to start; n = samples stored, 256 = finished */
static uint32_t recording, seen;
#endif

void SysTick_Handler(void) {
#ifdef TEMPO_TICKS
    if (tick >= TEMPO_TICKS) return;
#endif
    uint32_t t0 = CYCCNT;
    io_read();
    tempo_tick();
    io_write();
    uint32_t d = CYCCNT - t0;
    tempo_last_cycles = d;
    if (d > tempo_max_cycles) tempo_max_cycles = d;
    if (d > 16000) tempo_over_1ms++;
#ifdef TEMPO_TICKS
    if (tick >= TEMPO_TICKS) tempo_done = 0xD0FE;
#endif
#ifdef TEMPO_TRACE
    if (tempo_trace_arm != seen) { seen = tempo_trace_arm; tempo_trace_n = 0; recording = 1; }   /* the debugger writes a new value to start */
    if (recording) {
        tempo_trace[tempo_trace_n++] = tempo_trace_value();
        if (tempo_trace_n == 256) recording = 0;
    }
#endif
}

int main(void) {
    io_init();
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

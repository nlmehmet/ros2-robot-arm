MEMORY
{
    rom (rx)  : ORIGIN = 0x08000000, LENGTH = 64K
    ram (rwx) : ORIGIN = 0x20000000, LENGTH = 20K
}

INCLUDE cortex-m-generic.ld

/* Leave room for the main loop, USB callbacks and the SysTick exception frame. */
__stack_reserve = 2048;
ASSERT(end <= _stack - __stack_reserve, "STM32F103C8 SRAM overflow (including stack reserve)")

#include "joystick.h"
#include "usb_cdc.h"

#include <libopencm3/cm3/systick.h>
#include <libopencm3/stm32/adc.h>
#include <libopencm3/stm32/flash.h>
#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/rcc.h>

enum { CORE_HZ = 72000000, SEND_PERIOD_MS = 20, ADC_WAIT = 4096, STARTUP_WAIT = 1000000 };

// Raw counts. Adjust each triplet to match the installed joystick if needed.
static struct axis_calibration x_axis = {0, 2048, 4095};
static struct axis_calibration y_axis = {0, 2048, 4095};
static volatile uint32_t milliseconds;

void sys_tick_handler(void)
{
    ++milliseconds;
}

static bool wait_register(volatile const uint32_t *reg, uint32_t mask, uint32_t expected,
                          unsigned limit)
{
    for (unsigned i = 0; i < limit; ++i) {
        if ((*reg & mask) == expected) {
            return true;
        }
    }
    return false;
}

static bool clock_setup(void)
{
    // Reset starts on HSI. An 8 MHz HSE crystal feeds the 72 MHz PLL and its 48 MHz USB output.
    rcc_osc_on(RCC_HSE);
    if (!wait_register(&RCC_CR, RCC_CR_HSERDY, RCC_CR_HSERDY, STARTUP_WAIT)) {
        return false;
    }
    flash_set_ws(FLASH_ACR_LATENCY_2WS);
    rcc_set_ppre1(RCC_CFGR_PPRE_DIV2);
    rcc_set_adcpre(RCC_CFGR_ADCPRE_DIV6);
    rcc_set_pll_source(RCC_CFGR_PLLSRC_HSE_CLK);
    rcc_set_pllxtpre(RCC_CFGR_PLLXTPRE_HSE_CLK);
    rcc_set_pll_multiplication_factor(RCC_CFGR_PLLMUL_PLL_CLK_MUL9);
    rcc_set_usbpre(RCC_CFGR_USBPRE_PLL_CLK_DIV1_5);
    rcc_osc_on(RCC_PLL);
    if (!wait_register(&RCC_CR, RCC_CR_PLLRDY, RCC_CR_PLLRDY, STARTUP_WAIT)) {
        return false;
    }
    rcc_set_sysclk_source(RCC_CFGR_SW_SYSCLKSEL_PLLCLK);
    return wait_register(&RCC_CFGR, RCC_CFGR_SWS,
                         RCC_CFGR_SWS_SYSCLKSEL_PLLCLK << RCC_CFGR_SWS_SHIFT, STARTUP_WAIT);
}

static bool startup_delay(uint32_t duration_ms)
{
    const uint32_t start = milliseconds;
    for (unsigned i = 0; i < STARTUP_WAIT; ++i) {
        if (milliseconds - start >= duration_ms) {
            return true;
        }
    }
    return false;
}

static bool adc_setup(void)
{
    rcc_periph_clock_enable(RCC_ADC1);
    adc_set_sample_time_on_all_channels(ADC1, ADC_SMPR_SMP_239DOT5CYC);
    adc_power_on(ADC1);
    if (!startup_delay(1)) {
        return false;
    }
    ADC_CR2(ADC1) |= ADC_CR2_RSTCAL;
    if (!wait_register(&ADC_CR2(ADC1), ADC_CR2_RSTCAL, 0, ADC_WAIT)) {
        return false;
    }
    adc_calibrate_async(ADC1);
    if (!wait_register(&ADC_CR2(ADC1), ADC_CR2_CAL, 0, ADC_WAIT)) {
        return false;
    }
    adc_enable_external_trigger_regular(ADC1, ADC_CR2_EXTSEL_SWSTART);
    return true;
}

static bool adc_sample(uint8_t channel, uint16_t *result)
{
    adc_set_regular_sequence(ADC1, 1, &channel);
    adc_start_conversion_regular(ADC1);
    if (!wait_register(&ADC_SR(ADC1), ADC_SR_EOC, ADC_SR_EOC, ADC_WAIT)) {
        return false;
    }
    *result = adc_read_regular(ADC1);
    return true;
}

static _Noreturn void stop(void)
{
    for (;;) {
        __asm__ volatile ("wfi");
    }
}

int main(void)
{
    if (!clock_setup()) {
        stop();
    }
    systick_set_clocksource(STK_CSR_CLKSOURCE_AHB);
    systick_set_reload(CORE_HZ / 1000 - 1);
    systick_clear();
    systick_interrupt_enable();
    systick_counter_enable();

    rcc_periph_clock_enable(RCC_GPIOA);
    rcc_periph_clock_enable(RCC_GPIOB);
    gpio_set_mode(GPIOA, GPIO_MODE_INPUT, GPIO_CNF_INPUT_ANALOG, GPIO0 | GPIO1);
    gpio_set(GPIOB, GPIO0);
    gpio_set_mode(GPIOB, GPIO_MODE_INPUT, GPIO_CNF_INPUT_PULL_UPDOWN, GPIO0);

    // Hold D+ low for a fresh attach on boards with a fixed external D+ pull-up.
    gpio_clear(GPIOA, GPIO12);
    gpio_set_mode(GPIOA, GPIO_MODE_OUTPUT_2_MHZ, GPIO_CNF_OUTPUT_OPENDRAIN, GPIO12);
    const bool adc_ready = adc_setup();
    if (!startup_delay(20)) {
        stop();
    }
    usb_cdc_init();
    gpio_set_mode(GPIOA, GPIO_MODE_INPUT, GPIO_CNF_INPUT_FLOAT, GPIO12);

    struct center_measurement x_center = {0}, y_center = {0};
    struct button_filter button = {0};
    uint32_t last_sample = milliseconds, last_send = last_sample, sequence = 0;
    bool input_fault = !adc_ready;

    for (;;) {
        usb_cdc_poll();
        const bool open = usb_cdc_open();
        if (!open) {
            button = (struct button_filter){0};
        }

        const uint32_t now = milliseconds;
        if (input_fault || now == last_sample) {
            continue;
        }
        last_sample = now;
        uint16_t raw_x, raw_y;
        if (!adc_sample(0, &raw_x) || !adc_sample(1, &raw_y)) {
            input_fault = true;
            continue;
        }
        if (x_center.count < CENTER_SAMPLES) {
            center_add(&x_center, raw_x);
            center_add(&y_center, raw_y);
            if (x_center.count == CENTER_SAMPLES) {
                input_fault = !center_finish(&x_center, &x_axis) ||
                              !center_finish(&y_center, &y_axis);
            }
            continue;
        }
        if (!open) {
            continue;
        }

        const bool pressed = button_update(&button, gpio_get(GPIOB, GPIO0) == 0);
        if (now - last_send >= SEND_PERIOD_MS) {
            last_send = now;
            // USB PMA transfers round up to a halfword, so supply aligned zero padding.
            uint8_t frame[JOYSTICK_FRAME_SIZE] __attribute__((aligned(2))) = {0};
            const int16_t x = button.released ? axis_normalize(&x_axis, raw_x) : 0;
            const int16_t y = button.released ? axis_normalize(&y_axis, raw_y) : 0;
            const size_t length = joystick_encode(frame, sequence, x, y, pressed);
            if (usb_cdc_send(frame, length)) {
                ++sequence;
            }
        }
    }
}

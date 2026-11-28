/*
 * ============================================================================
 * File:        main.cpp
 * Author:      Nicholas Ramnarine
 * Student ID:  816041866
 * Date:        26/11/26
 * Platform:    Arduino MKR Zero (ATSAMD21G18A)
 *
 * Description:
 *   ECNG 3006 - Lab 3, Question 3
 *   Execution-time measurement of RTC routines rtc_read() and rtc_write().
 *   Reports average, median, max and min, and tests whether the data value,
 *   RTC run state and counter value affect execution time.
 *
 *   TC4/TC5 is a 32-bit free-running timer at 48 MHz.
 *   UART: SERCOM5, PB22 TX, PB23 RX, 115200 baud.
 * ============================================================================
 */

#include <sam.h>
#include <stdint.h>
#include <stdbool.h>
#include "rtc.h"

#define TEST_ITERATIONS 1000U
#define TIMER_FREQUENCY 48000000U

static uint32_t samples[TEST_ITERATIONS];
static uint32_t overhead = 0U;

/* ===========================================================================
 * UART - SERCOM5
 * ======================================================================== */

static void uart_init(void)
{
    PORT->Group[1].PINCFG[22].reg = PORT_PINCFG_PMUXEN;
    PORT->Group[1].PINCFG[23].reg = PORT_PINCFG_PMUXEN | PORT_PINCFG_INEN;
    PORT->Group[1].PMUX[11].reg = PORT_PMUX_PMUXE(3) | PORT_PMUX_PMUXO(3);

    PM->APBCMASK.reg |= PM_APBCMASK_SERCOM5;

    GCLK->CLKCTRL.reg = GCLK_CLKCTRL_ID_SERCOM5_CORE |
                        GCLK_CLKCTRL_GEN_GCLK0 |
                        GCLK_CLKCTRL_CLKEN;
    while (GCLK->STATUS.bit.SYNCBUSY);

    SERCOM5->USART.CTRLA.reg = SERCOM_USART_CTRLA_SWRST;
    while (SERCOM5->USART.SYNCBUSY.bit.SWRST);

    SERCOM5->USART.CTRLA.reg = SERCOM_USART_CTRLA_MODE_USART_INT_CLK |
                               SERCOM_USART_CTRLA_DORD |
                               SERCOM_USART_CTRLA_TXPO(1) |
                               SERCOM_USART_CTRLA_RXPO(3);

    SERCOM5->USART.BAUD.reg = 63019U;

    SERCOM5->USART.CTRLB.reg = SERCOM_USART_CTRLB_CHSIZE(0U) |
                               SERCOM_USART_CTRLB_TXEN |
                               SERCOM_USART_CTRLB_RXEN;
    while (SERCOM5->USART.SYNCBUSY.bit.CTRLB);

    SERCOM5->USART.CTRLA.bit.ENABLE = 1U;
    while (SERCOM5->USART.SYNCBUSY.bit.ENABLE);
}

static void uart_puts(const char *s)
{
    while (*s != '\0')
    {
        while (!SERCOM5->USART.INTFLAG.bit.DRE);
        SERCOM5->USART.DATA.reg = (uint8_t)*s++;
    }
}

static void uart_putu(uint32_t value)
{
    char buffer[11];
    int i = 10;

    buffer[i] = '\0';
    do
    {
        buffer[--i] = (char)('0' + (value % 10U));
        value /= 10U;
    }
    while (value != 0U);

    uart_puts(&buffer[i]);
}

/* ===========================================================================
 * TC4/TC5 - 32-bit execution-time timer
 * ======================================================================== */

static bool timer_init(void)
{
    PM->APBCMASK.reg |= PM_APBCMASK_TC4 | PM_APBCMASK_TC5;

    GCLK->CLKCTRL.reg = GCLK_CLKCTRL_ID_TC4_TC5 |
                        GCLK_CLKCTRL_GEN_GCLK0 |
                        GCLK_CLKCTRL_CLKEN;
    while (GCLK->STATUS.bit.SYNCBUSY);

    TC4->COUNT32.CTRLA.reg = TC_CTRLA_SWRST;
    while (TC4->COUNT32.CTRLA.bit.SWRST);
    while (TC4->COUNT32.STATUS.bit.SYNCBUSY);

    TC4->COUNT32.CTRLA.reg = TC_CTRLA_MODE_COUNT32 | TC_CTRLA_PRESCALER_DIV1;
    while (TC4->COUNT32.STATUS.bit.SYNCBUSY);

    TC4->COUNT32.CTRLA.bit.ENABLE = 1U;
    while (TC4->COUNT32.STATUS.bit.SYNCBUSY);

    /* Continuous read-synchronisation of COUNT (register offset 0x10) */
    TC4->COUNT32.READREQ.reg = TC_READREQ_RCONT | TC_READREQ_ADDR(0x10U);
    while (TC4->COUNT32.STATUS.bit.SYNCBUSY);

    return true;
}

static inline uint32_t timer_read(void)
{
    return TC4->COUNT32.COUNT.reg;
}

/* ===========================================================================
 * Statistics
 * ======================================================================== */

/* Minimum cost of two back-to-back timer reads */
static uint32_t timer_measure_overhead(void)
{
    uint32_t minimum = 0xFFFFFFFFU;

    for (uint32_t i = 0U; i < TEST_ITERATIONS; i++)
    {
        uint32_t a = timer_read();
        uint32_t b = timer_read();
        uint32_t d = b - a;

        if (d < minimum)
        {
            minimum = d;
        }
    }
    return minimum;
}

static uint32_t ticks_to_us(uint32_t ticks)
{
    return (uint32_t)(((uint64_t)ticks * 1000000ULL) / TIMER_FREQUENCY);
}

static void record(uint32_t index, uint32_t start, uint32_t end)
{
    uint32_t elapsed = end - start;

    samples[index] = (elapsed > overhead) ? (elapsed - overhead) : 0U;
}

static void sort_samples(void)
{
    for (uint32_t i = 1U; i < TEST_ITERATIONS; i++)
    {
        uint32_t key = samples[i];
        uint32_t j = i;

        while ((j > 0U) && (samples[j - 1U] > key))
        {
            samples[j] = samples[j - 1U];
            j--;
        }
        samples[j] = key;
    }
}

static void print_line(const char *label, uint32_t ticks)
{
    uart_puts("  ");
    uart_puts(label);
    uart_putu(ticks);
    uart_puts(" ticks, ");
    uart_putu(ticks_to_us(ticks));
    uart_puts(" us\r\n");
}

static void print_stats(const char *name)
{
    uint64_t total = 0U;

    for (uint32_t i = 0U; i < TEST_ITERATIONS; i++)
    {
        total += samples[i];
    }

    sort_samples();

    uart_puts("\r\n");
    uart_puts(name);
    uart_puts("\r\n");

    print_line("Average: ", (uint32_t)(total / TEST_ITERATIONS));
    print_line("Median:  ", samples[TEST_ITERATIONS / 2U]);
    print_line("Maximum: ", samples[TEST_ITERATIONS - 1U]);
    print_line("Minimum: ", samples[0]);
}

/* ===========================================================================
 * Test helpers
 * ======================================================================== */

static void fail(const char *msg)
{
    uart_puts("ERROR: ");
    uart_puts(msg);
    uart_puts("\r\n");
    while (1);
}

/* Time rtc_read(). Counter state is set up by the caller. */
static void test_read(const char *name)
{
    for (uint32_t i = 0U; i < TEST_ITERATIONS; i++)
    {
        uint32_t start = timer_read();
        (void)rtc_read();
        uint32_t end = timer_read();

        record(i, start, end);
    }
    print_stats(name);
}

/* Time rtc_write(value). If restart is true the RTC is running before each
   call (restarted outside the timed region); otherwise it is already stopped
   after the first call. */
static void test_write(const char *name, uint32_t value, bool restart)
{
    for (uint32_t i = 0U; i < TEST_ITERATIONS; i++)
    {
        uint32_t start = timer_read();
        bool ok = rtc_write(value);
        uint32_t end = timer_read();

        if (!ok)
        {
            fail("rtc_write failed");
        }
        record(i, start, end);

        if (restart && !rtc_start())
        {
            fail("rtc_start failed");
        }
    }
    print_stats(name);
}

/* ===========================================================================
 * Main
 * ======================================================================== */

int main(void)
{
    uart_init();

    uart_puts("\r\nECNG 3006 - Lab 3 Question 3\r\n");
    uart_puts("RTC Execution-Time Measurement\r\n");

    if (!timer_init())
    {
        fail("timer init failed");
    }
    uart_puts("TC4 timer initialised at 48 MHz.\r\n");

    if (!rtc_init())
    {
        fail("rtc_init failed");
    }
    if (!rtc_write(0U))
    {
        fail("initial write failed");
    }
    if (!rtc_start())
    {
        fail("rtc_start failed");
    }
    uart_puts("RTC initialised and started.\r\n");

    overhead = timer_measure_overhead();
    uart_puts("Timer overhead: ");
    uart_putu(overhead);
    uart_puts(" ticks\r\n");

    /* ---- rtc_read(): state and counter-value factors ---- */
    test_read("rtc_read() - RTC running");

    (void)rtc_write(0U);
    test_read("rtc_read() - RTC stopped, count = 0");

    (void)rtc_write(0xFFFFFFFFU);
    test_read("rtc_read() - RTC stopped, count = 0xFFFFFFFF");

    (void)rtc_start();

    /* ---- rtc_write(): baseline (RTC running before each call) ---- */
    test_write("rtc_write(100) - RTC running before call", 100U, true);

    /* ---- rtc_write(): state factor (already stopped) ---- */
    test_write("rtc_write(100) - RTC already stopped", 100U, false);

    /* ---- rtc_write(): data-value factor ---- */
    test_write("rtc_write(0) - running", 0U, true);
    test_write("rtc_write(1) - running", 1U, true);
    test_write("rtc_write(0xFFFFFFFF) - running", 0xFFFFFFFFU, true);
    test_write("rtc_write(0xAAAAAAAA) - running", 0xAAAAAAAAU, true);
    test_write("rtc_write(0x55555555) - running", 0x55555555U, true);

    uart_puts("\r\nExecution-time testing completed.\r\n");

    while (1)
    {
    }

    return 0;
}

/* Keep Arduino framework entry points available */
extern "C"
{
    void setup(void)
    {
    }

    void loop(void)
    {
    }
}
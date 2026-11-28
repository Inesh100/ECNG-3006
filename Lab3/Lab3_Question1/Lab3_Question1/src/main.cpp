/*
 * File:        main.cpp
 * Author:      Nicholas Ramnarine
 * Student ID:  816041866
 * Platform:    Arduino MKR Zero (ATSAMD21G18A)
 *
 * Description:
 *   LED blink on PB08 timed by the SAMD21's dedicated RTC peripheral
 *   (32-bit counter mode, 32 Hz tick). No FreeRTOS.
 *   UART: SERCOM5, PB22 TX, PB23 RX, 115200 baud.
 */

#include <sam.h>
#include <stdint.h>
#include <stdbool.h>
#include "rtc.h"

#define RTC_TICKS_PER_500MS 16U   /* 32 Hz tick -> 16 ticks = 500 ms */

/* ---------- Raw SERCOM5 UART ---------- */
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

static void uart_putu(uint32_t v)
{
    char buf[11];
    int i = 10;

    buf[i] = '\0';
    do
    {
        buf[--i] = (char)('0' + (v % 10U));
        v /= 10U;
    }
    while (v != 0U);

    uart_puts(&buf[i]);
}

/* Block until the RTC has advanced by 'ticks' counts (wrap-safe). */
static void rtc_wait_ticks(uint32_t ticks)
{
    uint32_t start = rtc_read();

    while ((uint32_t)(rtc_read() - start) < ticks)
    {
    }
}

int main(void)
{
    uint32_t count = 0U;

    SystemInit();
    uart_init();

    uart_puts("\r\nRTC-timed LED blink\r\n");

    if (!rtc_init())
    {
        uart_puts("ERROR: RTC init failed.\r\n");
        while (1)
        {
        }
    }
    if (!rtc_write(0U) || !rtc_start())
    {
        uart_puts("ERROR: RTC start failed.\r\n");
        while (1)
        {
        }
    }

    /* PB08 (built-in LED) as output */
    PORT->Group[1].DIRSET.reg = PORT_PB08;

    while (1)
    {
        PORT->Group[1].OUTTGL.reg = PORT_PB08;

        uart_puts("toggle ");
        uart_putu(count++);
        uart_puts("  rtc=");
        uart_putu(rtc_read());
        uart_puts("\r\n");

        rtc_wait_ticks(RTC_TICKS_PER_500MS);
    }

    return 0;
}

extern "C"
{
    void setup(void)
    {
    }

    void loop(void)
    {
    }
}
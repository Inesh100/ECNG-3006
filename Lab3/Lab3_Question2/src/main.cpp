
/*
 * ============================================================================
 * File:        main.cpp
 * Author:      Nicholas Ramnarine
 * Student ID:  816041866
 * Date:        26/11/26
 * Platform:    Arduino MKR Zero (ATSAMD21G18A)
 *
 * Description:
 *   ECNG 3006 - Lab 3, Question 2
 *   Test application for the internal RTC peripheral.
 *
 *   The program initializes the RTC, starts the counter, reads its value,
 *   stops it, writes a new value, and verifies that it can restart.
 *
 *   UART: SERCOM5, PB22 TX, PB23 RX, 115200 baud.
 * ============================================================================
 */

#include <sam.h>
#include <stdint.h>
#include "rtc.h"

/* ===========================================================================
 * UART - SERCOM5
 * MKR Zero: Pin 14 = TX/PB22, Pin 13 = RX/PB23
 * ======================================================================== */

static void uart_init(void)
{
    /* Route PB22/PB23 to SERCOM5, peripheral function D */
    PORT->Group[1].PINCFG[22].reg = PORT_PINCFG_PMUXEN;

    PORT->Group[1].PINCFG[23].reg =
        PORT_PINCFG_PMUXEN | PORT_PINCFG_INEN;

    PORT->Group[1].PMUX[11].reg =
        PORT_PMUX_PMUXE(3) |
        PORT_PMUX_PMUXO(3);

    /* Enable SERCOM5 bus clock */
    PM->APBCMASK.reg |= PM_APBCMASK_SERCOM5;

    /* Connect SERCOM5 to GCLK0 */
    GCLK->CLKCTRL.reg =
        GCLK_CLKCTRL_ID_SERCOM5_CORE |
        GCLK_CLKCTRL_GEN_GCLK0 |
        GCLK_CLKCTRL_CLKEN;

    while (GCLK->STATUS.bit.SYNCBUSY);

    /* Reset SERCOM5 */
    SERCOM5->USART.CTRLA.reg = SERCOM_USART_CTRLA_SWRST;

    while (SERCOM5->USART.SYNCBUSY.bit.SWRST);

    /* Configure USART */
    SERCOM5->USART.CTRLA.reg =
        SERCOM_USART_CTRLA_MODE_USART_INT_CLK |
        SERCOM_USART_CTRLA_DORD |
        SERCOM_USART_CTRLA_TXPO(1) |
        SERCOM_USART_CTRLA_RXPO(3);

    /* Configure baud rate: 115200 baud at 48 MHz */
    SERCOM5->USART.BAUD.reg = 63019U;

    /* Enable transmitter and receiver */
    SERCOM5->USART.CTRLB.reg =
        SERCOM_USART_CTRLB_CHSIZE(0U) |
        SERCOM_USART_CTRLB_TXEN |
        SERCOM_USART_CTRLB_RXEN;

    while (SERCOM5->USART.SYNCBUSY.bit.CTRLB);

    /* Enable USART */
    SERCOM5->USART.CTRLA.bit.ENABLE = 1U;

    while (SERCOM5->USART.SYNCBUSY.bit.ENABLE);
}

/* Transmit a string */
static void uart_puts(const char *s)
{
    while (*s != '\0')
    {
        while (!SERCOM5->USART.INTFLAG.bit.DRE);

        SERCOM5->USART.DATA.reg = (uint8_t)*s++;
    }
}

/* Transmit an unsigned integer */
static void uart_putu(uint32_t value)
{
    char buffer[11];
    int i = 10;

    buffer[i] = '\0';

    do
    {
        buffer[--i] = '0' + (value % 10U);
        value /= 10U;
    }
    while (value != 0U);

    uart_puts(&buffer[i]);
}

/* ===========================================================================
 * Main RTC test application
 * ======================================================================== */

int main(void)
{
    uint32_t previous;
    uint32_t current;
    uint32_t count = 0U;

    /* Initialize system clocks */
    SystemInit();

    /* Initialize UART */
    uart_init();

    uart_puts("\r\nECNG 3006 - Lab 3 RTC Test\r\n");

    /* Test 1: Initialize RTC */
    uart_puts("Initializing RTC...\r\n");

    if (!rtc_init())
    {
        uart_puts("ERROR: RTC initialization failed.\r\n");
        while (1);
    }

    uart_puts("RTC initialized successfully.\r\n");

    /* Test 2: Write initial counter value */
    if (!rtc_write(0U))
    {
        uart_puts("ERROR: RTC initial write failed.\r\n");
        while (1);
    }

    uart_puts("Initial counter value written: 0\r\n");

    /* Test 3: Start RTC */
    if (!rtc_start())
    {
        uart_puts("ERROR: RTC start failed.\r\n");
        while (1);
    }

    uart_puts("RTC started successfully.\r\n");

    /* Repeatedly read the counter */
    while (1)
    {
        previous = rtc_read();

        /* Wait for approximately one second (32 RTC ticks) */
        do
        {
            current = rtc_read();
        }
        while ((uint32_t)(current - previous) < 32U);

        /* Display counter value */
        uart_puts("RTC count: ");
        uart_putu(current);
        uart_puts("\r\n");

        count++;

        /* Test stopping and writing after five readings */
        if (count >= 5U)
        {
            uart_puts("\r\nStopping RTC...\r\n");

            if (!rtc_stop())
            {
                uart_puts("ERROR: RTC stop failed.\r\n");
                while (1);
            }

            uart_puts("RTC stopped.\r\n");

            /* Write a new counter value */
            uart_puts("Writing counter value: 100\r\n");

            if (!rtc_write(100U))
            {
                uart_puts("ERROR: RTC write failed.\r\n");
                while (1);
            }

            /* Verify written value */
            current = rtc_read();

            uart_puts("Counter read-back: ");
            uart_putu(current);
            uart_puts("\r\n");

            /* Restart RTC */
            if (!rtc_start())
            {
                uart_puts("ERROR: RTC restart failed.\r\n");
                while (1);
            }

            uart_puts("RTC restarted successfully.\r\n\r\n");

            count = 0U;
        }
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

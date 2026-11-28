/*
 * ============================================================================
 * File:        rtc.c
 * Author:      Nicholas Ramnarine
 * Student ID:  816041866
 * Platform:    Arduino MKR Zero (ATSAMD21G18A)
 *
 * Description:
 *   Internal Real-Time Counter (RTC) peripheral driver.
 *
 *   Clock source: OSCULP32K (32.768 kHz) via GCLK generator 2
 *   Prescaler:    DIV1024
 *   Counter mode: 32-bit (MODE0)
 *   Tick rate:    32 Hz (about 31.25 ms per count)
 * ============================================================================
 */

#include "rtc.h"

#define RTC_SYNC_TIMEOUT (1000000UL)

/* Wait for RTC register synchronisation, with a timeout. */
static bool rtc_wait_sync(void)
{
    uint32_t timeout = RTC_SYNC_TIMEOUT;

    while (RTC->MODE0.STATUS.bit.SYNCBUSY)
    {
        timeout--;
        if (timeout == 0UL)
        {
            return false;
        }
    }

    return true;
}

bool rtc_init(void)
{
    /* Enable the RTC bus clock */
    PM->APBAMASK.reg |= PM_APBAMASK_RTC;

    /* Configure GCLK generator 2: divide by 1 */
    GCLK->GENDIV.reg = GCLK_GENDIV_ID(2) | GCLK_GENDIV_DIV(1);
    while (GCLK->STATUS.bit.SYNCBUSY)
    {
    }

    /* Source generator 2 from the internal 32.768 kHz OSCULP32K */
    GCLK->GENCTRL.reg = GCLK_GENCTRL_ID(2) |
                        GCLK_GENCTRL_SRC_OSCULP32K |
                        GCLK_GENCTRL_GENEN;
    while (GCLK->STATUS.bit.SYNCBUSY)
    {
    }

    /* Route generator 2 to the RTC */
    GCLK->CLKCTRL.reg = GCLK_CLKCTRL_ID_RTC |
                        GCLK_CLKCTRL_GEN_GCLK2 |
                        GCLK_CLKCTRL_CLKEN;
    while (GCLK->STATUS.bit.SYNCBUSY)
    {
    }

    /* Software reset */
    RTC->MODE0.CTRL.reg = RTC_MODE0_CTRL_SWRST;
    if (!rtc_wait_sync())
    {
        return false;
    }
    while (RTC->MODE0.CTRL.bit.SWRST)
    {
    }

    /* 32-bit counter mode, DIV1024 prescaler */
    RTC->MODE0.CTRL.reg = RTC_MODE0_CTRL_MODE_COUNT32 |
                          RTC_MODE0_CTRL_PRESCALER_DIV1024;

    return rtc_wait_sync();
}

bool rtc_start(void)
{
    RTC->MODE0.CTRL.bit.ENABLE = 1U;

    return rtc_wait_sync();
}

bool rtc_stop(void)
{
    RTC->MODE0.CTRL.bit.ENABLE = 0U;

    return rtc_wait_sync();
}

uint32_t rtc_read(void)
{
    /* Request synchronisation of COUNT (MODE0 register offset 0x10) */
    RTC->MODE0.READREQ.reg = RTC_READREQ_RREQ | RTC_READREQ_ADDR(0x10U);

    if (!rtc_wait_sync())
    {
        return 0UL;
    }

    return RTC->MODE0.COUNT.reg;
}

bool rtc_write(uint32_t value)
{
    /* Stop the counter before modifying it */
    if (!rtc_stop())
    {
        return false;
    }

    RTC->MODE0.COUNT.reg = value;

    return rtc_wait_sync();
}
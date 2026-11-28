
/*
 * ============================================================================
 * File:        rtc.c
 * Author:      Nicholas Ramnarine
 * Student ID:  816041866
 * Date:        26/11/26
 * Platform:    Arduino MKR Zero (ATSAMD21G18A)
 *
 * Description:
 *   ECNG 3006 - Lab 3, Question 2
 *   Internal Real-Time Counter (RTC) peripheral driver.
 *
 *   Clock source: OSCULP32K
 *   Prescaler:    DIV1024
 *   Counter mode: 32-bit
 *   Tick rate:    approximately 32 Hz
 * ============================================================================
 */

#include "rtc.h"

/* ---------------------------------------------------------------------------
 * Wait for RTC synchronization.
 * A timeout prevents the program from waiting indefinitely.
 * ------------------------------------------------------------------------- */

static bool rtc_wait_sync(void)
{
    uint32_t timeout = 1000000UL;

    while (RTC->MODE0.STATUS.bit.SYNCBUSY)
    {
        if (--timeout == 0U)
        {
            return false;
        }
    }

    return true;
}

/* ===========================================================================
 * Routine 1: Initialize RTC
 * ======================================================================== */

bool rtc_init(void)
{
    /* Enable the RTC bus clock */
    PM->APBAMASK.reg |= PM_APBAMASK_RTC;

    /* Configure Generic Clock Generator 2 */
    GCLK->GENDIV.reg =
        GCLK_GENDIV_ID(2) |
        GCLK_GENDIV_DIV(1);

    while (GCLK->STATUS.bit.SYNCBUSY);

    /* Select the internal 32.768 kHz low-power oscillator */
    GCLK->GENCTRL.reg =
        GCLK_GENCTRL_ID(2) |
        GCLK_GENCTRL_SRC_OSCULP32K |
        GCLK_GENCTRL_GENEN;

    while (GCLK->STATUS.bit.SYNCBUSY);

    /* Connect Generic Clock Generator 2 to the RTC */
    GCLK->CLKCTRL.reg =
        GCLK_CLKCTRL_ID_RTC |
        GCLK_CLKCTRL_GEN_GCLK2 |
        GCLK_CLKCTRL_CLKEN;

    while (GCLK->STATUS.bit.SYNCBUSY);

    /* Reset RTC */
    RTC->MODE0.CTRL.reg = RTC_MODE0_CTRL_SWRST;

    if (!rtc_wait_sync())
    {
        return false;
    }

    while (RTC->MODE0.CTRL.bit.SWRST);

    /* Configure 32-bit counter mode and DIV1024 prescaler */
    RTC->MODE0.CTRL.reg =
        RTC_MODE0_CTRL_MODE_COUNT32 |
        RTC_MODE0_CTRL_PRESCALER_DIV1024;

    if (!rtc_wait_sync())
    {
        return false;
    }

    return true;
}

/* ===========================================================================
 * Routine 2: Start RTC
 * ======================================================================== */

bool rtc_start(void)
{
    RTC->MODE0.CTRL.bit.ENABLE = 1U;

    return rtc_wait_sync();
}

/* ===========================================================================
 * Routine 3: Stop RTC
 * ======================================================================== */

bool rtc_stop(void)
{
    RTC->MODE0.CTRL.bit.ENABLE = 0U;

    return rtc_wait_sync();
}

/* ===========================================================================
 * Routine 4: Read RTC counter
 * ======================================================================== */

uint32_t rtc_read(void)
{
    /* Request synchronization of the COUNT register.
       COUNT register address in MODE0 = 0x10. */
    RTC->MODE0.READREQ.reg =
        RTC_READREQ_RREQ |
        RTC_READREQ_ADDR(0x10);

    if (!rtc_wait_sync())
    {
        return 0U;
    }

    return RTC->MODE0.COUNT.reg;
}

/* ===========================================================================
 * Routine 5: Write RTC counter
 * ======================================================================== */

bool rtc_write(uint32_t value)
{
    /* Stop counter before modifying its value */
    if (!rtc_stop())
    {
        return false;
    }

    /* Write the requested counter value */
    RTC->MODE0.COUNT.reg = value;

    return rtc_wait_sync();
}

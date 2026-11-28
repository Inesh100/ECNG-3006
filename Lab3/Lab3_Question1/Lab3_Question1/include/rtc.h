/*
 * ============================================================================
 * File:        rtc.h
 * Author:      Nicholas Ramnarine
 * Student ID:  816041866
 * Description: Header file for the SAMD21 internal RTC peripheral driver
 *              (32-bit counter mode, 32 Hz tick).
 * ============================================================================
 */

#ifndef RTC_H
#define RTC_H

#include <stdint.h>
#include <stdbool.h>
#include "sam.h"

#ifdef __cplusplus
extern "C" {
#endif

bool     rtc_init(void);              /* Configure clock, mode, prescaler  */
bool     rtc_start(void);             /* Enable the counter                */
bool     rtc_stop(void);              /* Disable the counter               */
uint32_t rtc_read(void);              /* Read synchronised 32-bit COUNT    */
bool     rtc_write(uint32_t value);   /* Stop counter and write COUNT      */

#ifdef __cplusplus
}
#endif

#endif /* RTC_H */
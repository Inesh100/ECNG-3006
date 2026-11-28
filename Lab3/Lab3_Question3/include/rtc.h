
/*
 * ============================================================================
 * File:        rtc.h
 * Author:      Nicholas Ramnarine
 * Student ID:  816041866
 * Description: Header file for the internal RTC peripheral driver.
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

bool rtc_init(void);
bool rtc_start(void);
bool rtc_stop(void);
uint32_t rtc_read(void);
bool rtc_write(uint32_t value);

#ifdef __cplusplus
}
#endif

#endif

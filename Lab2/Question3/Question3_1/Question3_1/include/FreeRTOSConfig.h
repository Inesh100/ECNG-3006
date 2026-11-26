#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

#define APP_FREERTOS_CONFIG                 1

/* ---------------------------------------------------------------------------
 * Scheduler
 * ------------------------------------------------------------------------- */
#ifndef EXPERIMENT
#define EXPERIMENT                          3
#endif

#if ( EXPERIMENT == 0 ) || ( EXPERIMENT == 1 )
#define configUSE_PREEMPTION                0
#else
#define configUSE_PREEMPTION                1
#endif
#define configUSE_TIME_SLICING              1
#define configCPU_CLOCK_HZ                  ( 48000000UL )
#define configTICK_RATE_HZ                  ( ( TickType_t ) 1000 )
#define configMAX_PRIORITIES                ( 4 )
#define configMINIMAL_STACK_SIZE            ( ( unsigned short ) 128 )
#define configMAX_TASK_NAME_LEN             ( 16 )
#define configUSE_16_BIT_TICKS              0
#define configIDLE_SHOULD_YIELD             1

/* ---------------------------------------------------------------------------
 * Memory allocation
 * ------------------------------------------------------------------------- */
#define configSUPPORT_STATIC_ALLOCATION     0
#define configSUPPORT_DYNAMIC_ALLOCATION    1
#define configTOTAL_HEAP_SIZE               ( ( size_t ) ( 8 * 1024 ) )

/* ---------------------------------------------------------------------------
 * Synchronisation objects
 * ------------------------------------------------------------------------- */
#define configUSE_MUTEXES                   1
#define configUSE_RECURSIVE_MUTEXES         0
#define configUSE_COUNTING_SEMAPHORES       0
#define configUSE_QUEUE_SETS                0
#define configQUEUE_REGISTRY_SIZE           0

/* ---------------------------------------------------------------------------
 * Hook functions (implemented in main.c)
 * ------------------------------------------------------------------------- */
#define configUSE_IDLE_HOOK                 0
#define configUSE_TICK_HOOK                 0
#define configUSE_MALLOC_FAILED_HOOK        1
#define configCHECK_FOR_STACK_OVERFLOW      2

/* ---------------------------------------------------------------------------
 * Trace & features
 * ------------------------------------------------------------------------- */
#define configUSE_TRACE_FACILITY            1
#define configUSE_STATS_FORMATTING_FUNCTIONS 0
#define configGENERATE_RUN_TIME_STATS       0
#define configUSE_APPLICATION_TASK_TAG      1
#define configUSE_CO_ROUTINES               0
#define configMAX_CO_ROUTINE_PRIORITIES     ( 1 )
#define configUSE_TIMERS                    0

/* ---------------------------------------------------------------------------
 * Optional API functions
 * ------------------------------------------------------------------------- */
#define INCLUDE_vTaskDelay                  1
#define INCLUDE_vTaskDelayUntil             0
#define INCLUDE_vTaskPrioritySet            0
#define INCLUDE_uxTaskPriorityGet           1
#define INCLUDE_vTaskDelete                 0
#define INCLUDE_vTaskSuspend                1
#define INCLUDE_xTaskGetCurrentTaskHandle   0
#define INCLUDE_uxTaskGetStackHighWaterMark 0
#define INCLUDE_xTaskGetIdleTaskHandle      0
#define INCLUDE_eTaskGetState               0

/* ---------------------------------------------------------------------------
 * Trace hooks: drive D0 (PA22), D1 (PA23), D2 (PA10) HIGH while running
 * ------------------------------------------------------------------------- */
#define TRACE_PORTA_OUTCLR  ( *( volatile unsigned long * ) 0x41004414UL )
#define TRACE_PORTA_OUTSET  ( *( volatile unsigned long * ) 0x41004418UL )

#define traceTASK_SWITCHED_IN() \
    ( TRACE_PORTA_OUTSET = ( unsigned long ) pxCurrentTCB->pxTaskTag )
#define traceTASK_SWITCHED_OUT() \
    ( TRACE_PORTA_OUTCLR = ( unsigned long ) pxCurrentTCB->pxTaskTag )

/* ---------------------------------------------------------------------------
 * Assert & library compatibility
 * ------------------------------------------------------------------------- */
#define configASSERT( x )                                   \
    if( ( x ) == 0 ) { taskDISABLE_INTERRUPTS(); for( ;; ) { } }

#define configCAL_FACTOR    ( 48000000UL / 6000UL )

/* ---------------------------------------------------------------------------
 * Cortex-M0+ interrupt priorities (SAMD21 uses 2 NVIC priority bits)
 * ------------------------------------------------------------------------- */
#define configPRIO_BITS                                 2
#define configLIBRARY_LOWEST_INTERRUPT_PRIORITY         0x03
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY    0x01

#define configKERNEL_INTERRUPT_PRIORITY \
    ( configLIBRARY_LOWEST_INTERRUPT_PRIORITY << ( 8 - configPRIO_BITS ) )
#define configMAX_SYSCALL_INTERRUPT_PRIORITY \
    ( configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY << ( 8 - configPRIO_BITS ) )

#define vPortSVCHandler     SVC_Handler
#define xPortPendSVHandler  PendSV_Handler

#endif /* FREERTOS_CONFIG_H */

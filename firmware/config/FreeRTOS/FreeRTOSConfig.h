/*
 * FreeRTOS V202107.00
 * Copyright (C) 2020 Amazon.com, Inc. or its affiliates.  All Rights Reserved.
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy of
 * this software and associated documentation files (the "Software"), to deal in
 * the Software without restriction, including without limitation the rights to
 * use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of
 * the Software, and to permit persons to whom the Software is furnished to do so,
 * subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS
 * FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR
 * COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER
 * IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN
 * CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
 *
 * http://www.FreeRTOS.org
 * http://aws.amazon.com/freertos
 *
 * 1 tab == 4 spaces!
 */

#ifndef MIOLINK_FREERTOS_CONFIG_H
#define MIOLINK_FREERTOS_CONFIG_H

/* Pull SYS_CLK_HZ from the Pico SDK so configCPU_CLOCK_HZ tracks the SDK clock setup
 * (e.g. 200 MHz when PICO_USE_FASTEST_SUPPORTED_CLOCK=1, 125 MHz otherwise). */
#include "hardware/platform_defs.h"

#if defined(PICO_RP2350)
/* ARM_NTZ port settings: Cortex-M33 secure-only, no TrustZone. */
#define configENABLE_FPU                     (1)
#define configENABLE_MPU                     (0)
#define configENABLE_TRUSTZONE               (0)
#define configRUN_FREERTOS_SECURE_ONLY       (1)
/* M33 NVIC: 4-bit priority */
#define configMAX_SYSCALL_INTERRUPT_PRIORITY (16)
#endif

/*-----------------------------------------------------------
 * Application specific definitions.
 *
 * These definitions should be adjusted for your particular hardware and
 * application requirements.
 *
 * THESE PARAMETERS ARE DESCRIBED WITHIN THE 'CONFIGURATION' SECTION OF THE
 * FreeRTOS API DOCUMENTATION AVAILABLE ON THE FreeRTOS.org WEB SITE.
 *
 * See http://www.freertos.org/a00110.html
 *----------------------------------------------------------*/

/* Scheduler Related */
#define configUSE_PREEMPTION     1
#define configUSE_TICKLESS_IDLE  0
#define configUSE_IDLE_HOOK      0
#define configUSE_TICK_HOOK      0
#define configTICK_RATE_HZ       ((TickType_t)CONFIG_FREERTOS_TICK_RATE_HZ)
#define configMAX_PRIORITIES     5
#define configMINIMAL_STACK_SIZE ((configSTACK_DEPTH_TYPE)128)
#define configCPU_CLOCK_HZ       ((unsigned long)SYS_CLK_HZ)
#define configUSE_16_BIT_TICKS   0

#define configIDLE_SHOULD_YIELD 0

/* Synchronization Related */
#define configUSE_MUTEXES                       1
#define configUSE_RECURSIVE_MUTEXES             1
#define configUSE_APPLICATION_TASK_TAG          0
#define configUSE_COUNTING_SEMAPHORES           1
#define configQUEUE_REGISTRY_SIZE               8
#define configUSE_QUEUE_SETS                    0
#define configUSE_TIME_SLICING                  1
/* Invariant: stateful newlib APIs (stdio/errno/strtok/malloc-heavy Black Magic code) are confined to
 * the single GDB task on core 1. Enable configUSE_NEWLIB_REENTRANT if another task ever uses them. */
#define configUSE_NEWLIB_REENTRANT              0
#define configENABLE_BACKWARD_COMPATIBILITY     1
#define configNUM_THREAD_LOCAL_STORAGE_POINTERS 0

/* System */
#define configSTACK_DEPTH_TYPE           uint32_t
#define configMESSAGE_BUFFER_LENGTH_TYPE size_t

/* Memory allocation related definitions. */
#define configSUPPORT_STATIC_ALLOCATION  0
#define configSUPPORT_DYNAMIC_ALLOCATION 1
#if defined(PICO_RP2350)
#define configTOTAL_HEAP_SIZE (32 * 1024)
#else
#define configTOTAL_HEAP_SIZE (30 * 1024)
#endif
#define configAPPLICATION_ALLOCATED_HEAP 0

#define configMAX_TASK_NAME_LEN 32

/* Hook function related definitions. */
#define configCHECK_FOR_STACK_OVERFLOW     2
#define configUSE_MALLOC_FAILED_HOOK       1
#define configUSE_DAEMON_TASK_STARTUP_HOOK 0

/* Run time and task stats gathering related definitions. */
#define configGENERATE_RUN_TIME_STATS        0
#define configUSE_TRACE_FACILITY             1
#define configUSE_STATS_FORMATTING_FUNCTIONS 0
#define configRECORD_STACK_HIGH_ADDRESS      1

/* Co-routine related definitions. */
#define configUSE_CO_ROUTINES           0
#define configMAX_CO_ROUTINE_PRIORITIES 1

/* Software timer related definitions. */
#define configUSE_TIMERS                       1
#define configTIMER_TASK_PRIORITY              (configMAX_PRIORITIES - 1)
#define configTIMER_QUEUE_LENGTH               10
#define configTIMER_TASK_STACK_DEPTH           256
#define configTIMER_SERVICE_TASK_CORE_AFFINITY (0x01)

/* SMP port only */
#define configNUMBER_OF_CORES         CONFIG_NUMBER_OF_CORES
#define configTICK_CORE               0
#define configRUN_MULTIPLE_PRIORITIES 1
#define configUSE_PASSIVE_IDLE_HOOK   0

#if (CONFIG_NUMBER_OF_CORES > 2)
#error "RP2040 and RP2350 each have only 2 cores"
#endif

/* RP2040/RP2350 Pico SDK interop: required in both single-core and SMP builds so pico_sync
 * mutexes (including PICO_USE_MALLOC_MUTEX) and sleep_ms() yield to FreeRTOS instead of spinning. */
#define configSUPPORT_PICO_SYNC_INTEROP (1)
#define configSUPPORT_PICO_TIME_INTEROP (1)

#if (configNUMBER_OF_CORES > 1)
#define configUSE_CORE_AFFINITY (1)
#else
#define configUSE_CORE_AFFINITY (0)
#endif

/* Kernel invariant checks must survive Release: assert() compiles out under NDEBUG, and a task
 * that continues on a broken kernel invariant corrupts memory silently. The kernel runs from RAM
 * on RP2040, so the Release form is a bare trap (a few bytes per site) rather than panic(); the
 * HardFault it raises reaches miolink_panic through isr_hardfault, which reboots the probe. */
#if !defined(__ASSEMBLER__)
/* Both Debug and Release trap into isr_hardfault() -> miolink_panic() rather than calling
 * newlib assert()/printf()/_write(), which takes FreeRTOS mutexes and violates Core 1 stdio affinity. */
#define configASSERT(x)         \
    do {                        \
        if (!(x)) {             \
            __builtin_trap();   \
        }                       \
    } while (0)
#endif

/* Set the following definitions to 1 to include the API function, or zero
to exclude the API function. */
#define INCLUDE_vTaskPrioritySet            1
#define INCLUDE_uxTaskPriorityGet           1
#define INCLUDE_vTaskDelete                 1
#define INCLUDE_vTaskSuspend                0
#define INCLUDE_vTaskDelayUntil             0
#define INCLUDE_vTaskDelay                  1
#define INCLUDE_xTaskGetSchedulerState      0
#define INCLUDE_xTaskGetCurrentTaskHandle   1
#define INCLUDE_uxTaskGetStackHighWaterMark 0
#define INCLUDE_xTaskGetIdleTaskHandle      0
#define INCLUDE_eTaskGetState               0
#define INCLUDE_xTimerPendFunctionCall      1
#define INCLUDE_xTaskAbortDelay             0
#define INCLUDE_xTaskGetHandle              1
#define INCLUDE_xTaskResumeFromISR          0
#define INCLUDE_xQueueGetMutexHolder        1

#if defined(ENABLE_SEGGER_SYSVIEW)
#include "SEGGER_SYSVIEW_FreeRTOS.h"
#endif

#endif /* MIOLINK_FREERTOS_CONFIG_H */
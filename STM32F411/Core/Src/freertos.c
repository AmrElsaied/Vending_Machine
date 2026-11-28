/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/** Debug UART, defined in main.c. Declared here rather than pulled in from a
 *  header so the fault hooks depend on nothing that could itself be broken. */
extern UART_HandleTypeDef huart6;

/* USER CODE END Variables */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/**
 * @brief Emit a string on the debug UART without touching the RTOS or the heap
 *
 * @details Deliberately not SYS_LogInfo(). The logger formats into a stack
 *          buffer and hands it to HAL_UART_Transmit_IT, which returns before
 *          the transfer completes -- fine normally, useless in a fault handler
 *          where the stack is exactly what has been corrupted and where the
 *          scheduler must not be re-entered. This spins on the peripheral
 *          instead, so the message is out of the shift register before the
 *          function returns.
 */
static void fault_print(const char *s)
{
    if (s == NULL) {
        return;
    }
    (void)HAL_UART_Transmit(&huart6, (uint8_t *)s, (uint16_t)strlen(s), 1000U);
}

/**
 * @brief Stack overflow hook -- configCHECK_FOR_STACK_OVERFLOW == 2
 *
 * @param xTask     Handle of the offending task
 * @param pcTaskName Its name
 *
 * @note Halts rather than continuing. By the time this runs the task's stack
 *       has already been written past, so whatever lives below it in RAM is
 *       suspect -- carrying on would trade a diagnosable stop for an
 *       undiagnosable fault somewhere unrelated later.
 *
 * @warning Interrupts are left enabled on purpose. MDB RX is ISR-driven, and
 *       killing interrupts here would drop bus traffic and make the vending
 *       controller look broken in a way that has nothing to do with the actual
 *       fault. The loop below simply never returns to the scheduler.
 */
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;

    fault_print("\r\n\r\n*** STACK OVERFLOW in task: ");
    fault_print((pcTaskName != NULL) ? pcTaskName : "(unnamed)");
    fault_print(" ***\r\n"
                "*** halted -- raise this task's stack in system_tasks.c\r\n");

    for (;;) {
        /* nothing: leave the state intact for the debugger */
    }
}

/**
 * @brief Malloc failed hook -- configUSE_MALLOC_FAILED_HOOK == 1
 *
 * @note Only fires for the FreeRTOS heap (heap_4). wolfSSL allocates from its
 *       own static pool and never reaches here; a pool exhaustion shows up as
 *       a wolfSSL error code instead.
 */
void vApplicationMallocFailedHook(void)
{
    fault_print("\r\n\r\n*** FreeRTOS heap exhausted ***\r\n"
                "*** raise configTOTAL_HEAP_SIZE in FreeRTOSConfig.h\r\n");

    for (;;) {
    }
}

/* USER CODE END Application */


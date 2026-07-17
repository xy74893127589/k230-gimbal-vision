#include "FreeRTOS.h"
#include "gimbal_app.h"
#include "gimbal_board.h"
#include "task.h"
#include "ti_msp_dl_config.h"

static StaticTask_t s_idle_tcb;
static StackType_t s_idle_stack[configMINIMAL_STACK_SIZE];

int main(void)
{
    SYSCFG_DL_init();
    GimbalApp_Init();
    GimbalApp_StartTasks();
    vTaskStartScheduler();

    GimbalBoard_EmergencyStop();
    taskDISABLE_INTERRUPTS();
    for (;;) {
    }
}

void vApplicationMallocFailedHook(void)
{
    GimbalBoard_EmergencyStop();
    taskDISABLE_INTERRUPTS();
    for (;;) {
    }
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *name)
{
    (void)task;
    (void)name;
    GimbalBoard_EmergencyStop();
    taskDISABLE_INTERRUPTS();
    for (;;) {
    }
}

void vApplicationAssertHook(const char *file, int line)
{
    (void)file;
    (void)line;
    GimbalBoard_EmergencyStop();
    taskDISABLE_INTERRUPTS();
    for (;;) {
    }
}

void vApplicationGetIdleTaskMemory(StaticTask_t **task_buffer,
                                   StackType_t **stack_buffer,
                                   configSTACK_DEPTH_TYPE *stack_size)
{
    *task_buffer = &s_idle_tcb;
    *stack_buffer = s_idle_stack;
    *stack_size = configMINIMAL_STACK_SIZE;
}

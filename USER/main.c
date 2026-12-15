#include "function.h"
#include "perf_mon.h"
#include "FreeRTOS.h"
#include "task.h"

static void CommTaskEntry(void *parameters)
{
    (void)parameters;
    Robot_CommTask();
}

static void SensorTaskEntry(void *parameters)
{
    (void)parameters;
    Robot_SensorTask();
}

static void DiagnosticTaskEntry(void *parameters)
{
    (void)parameters;
    Robot_DiagnosticTask();
}

static void HealthTaskEntry(void *parameters)
{
    (void)parameters;
    Robot_HealthTask();
}

#if OPEN_LOOP_TEST
static void OpenLoopTaskEntry(void *parameters)
{
    (void)parameters;
    Funcation();
}
#endif

int main(void) {
    // 必须在任何其它初始化之前填充栈填充魔数，否则无法测得真实栈水位。
    // 栈边界由启动文件导出的 __initial_sp / __StackBottom 决定，
    // 填充区顶部保留 PERF_STACK_RESERVE_BYTES，因此本函数调用点之前
    // 的栈用量必须小于该值（main 入口处远小于 256 字节，满足约束）。
    Perf_StackFill();

    Init();

#if OPEN_LOOP_TEST
    if (xTaskCreate(OpenLoopTaskEntry, "open_loop", 512, NULL, 2, NULL) != pdPASS) {
        return 1;
    }
#else
    if (xTaskCreate(HealthTaskEntry, "health", 256, NULL, 4, NULL) != pdPASS) return 1;
    if (xTaskCreate(CommTaskEntry, "comm", 512, NULL, 3, NULL) != pdPASS) return 1;
    if (xTaskCreate(SensorTaskEntry, "sensors", 512, NULL, 3, NULL) != pdPASS) return 1;
    if (xTaskCreate(DiagnosticTaskEntry, "diagnostic", 512, NULL, 1, NULL) != pdPASS) return 1;
#endif

    vTaskStartScheduler();

    for (;;) {
        __asm volatile("nop");
    }
}

#include "function.h"
#include "perf_mon.h"

int main(void) {
    // 必须在任何其它初始化之前填充栈魔数，否则测不到真实栈水位。
    // 栈边界由启动文件导出的 __initial_sp/__StackBottom 给出，
    // 填充区顶部保留 PERF_STACK_RESERVE_BYTES，因此本函数调用点之前的
    // 栈使用必须小于该值（main 入口处远小于 256 字节，安全）。
    Perf_StackFill();

    Init();
    Funcation();
    return 0;
}

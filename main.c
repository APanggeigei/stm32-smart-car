#include "app_car.h"

int main(void)
{
    /* 初始化整个小车系统 */
    Car_Init();

    while (1)
    {
        /* 执行小车控制任务 */
        Car_Task();
    }
}

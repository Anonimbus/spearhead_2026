#ifndef __APP_H
#define __APP_H

#ifdef __cplusplus
#include "main.h"
#include "gpio.h"
// #include "adc.h"
#include "i2c.h"
#include "usart.h"
#include "tim.h"


class Gripper
{
public:
    uint32_t robot_loop_tick;

    Gripper();


    void gripper_init();
    void gripper_run();
};

extern "C"
{
#endif
    void run_robot();

#ifdef __cplusplus
}
#endif

#endif // __APP_H
#ifndef __APP_H
#define __APP_H

#ifdef __cplusplus
#include "main.h"
#include "gpio.h"
// #include "adc.h"
#include "i2c.h"
#include "usart.h"
#include "tim.h"

#include "sensors/as5600.hpp"
// #include "sensors/as5600_adc.hpp"
#include "actuators/motor.hpp"
#include "controllers/pid.hpp"

#define ROBOT_LOOP_TIME_MS 10
#define MAX_MOTOR_OMEGA 10
#define PID_TOLERANCE 0.01

class Gripper
{
public:
    uint32_t robot_loop_tick;
    float current_angle;

    Gripper();

    PID pid;
    AS5600 encoder;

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
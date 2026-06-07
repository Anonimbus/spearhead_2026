#ifndef __APP_H
#define __APP_H

#ifdef __cplusplus
#include "main.h"
#include "gpio.h"
// #include "adc.h"
#include "can.h"
#include "i2c.h"
#include "tim.h"

#include "sensors/as5600.hpp"
// #include "sensors/as5600_adc.hpp"
#include "actuators/motor.hpp"
#include "controllers/pid.hpp"
#include "communication/can.hpp"

#define ROBOT_LOOP_TIME_MS 10
#define MAX_MOTOR_OMEGA 8.0f
#define MAX_MOTOR_PWM 0.5f
#define PID_TOLERANCE 0.05f

CANFrame frame;
class Gripper
{
public:
    uint32_t robot_loop_tick;
    float current_angle;
    uint16_t encoder_fail_count;
    Gripper();

    PID pid;
    AS5600 encoder;
    Motor motor;
    CAN can;

    void gripper_init();
    void gripper_run();
    void recover_i2c();
    float uint_to_float(uint32_t x, float xmin, float xmax, uint8_t bits);
    uint32_t float_to_uint(float x, float xmin, float xmax, uint8_t bits);
};

extern "C"
{
#endif
    void run_robot();

#ifdef __cplusplus
}
#endif

#endif // __APP_H
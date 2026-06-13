#ifndef __APP_H
#define __APP_H

#ifdef __cplusplus
#include "main.h"
#include "gpio.h"
#include "can.h"
#include "tim.h"

#include "actuators/motor.hpp"
#include "actuators/servo.hpp"
#include "controllers/pid.hpp"
#include "communication/can.hpp"
#include "sensors/encoder.hpp"

#define ROBOT_LOOP_TIME_MS 10
#define MAX_MOTOR_OMEGA 8.0f
#define MAX_MOTOR_PWM 0.5f
#define PID_TOLERANCE 20.0f

#define KP_VAL 0.25f
#define KI_VAL 0.4f
#define KD_VAL 0.008f

#define HOMING_SPEED 0.05f

#define ENTER_MIT 0xFC;
#define EXIT_MIT 0xFD;

extern CANFrame frame;

enum GripperState {
    UNKNOWN,
    HOME,
    VERTICALLY_UPWARDS,
    READY_TO_GRIP,
};

class Gripper
{
public:
    uint32_t robot_loop_tick;
    
    float current_angle;
    GripperState gripper_state = GripperState::UNKNOWN;
    int32_t encoder_count = 0;
    int32_t homed_encoder_count = 0;
    
    bool homed = false;
    bool IS_PID_ACTIVE = true;

    Gripper();

    PID pid;
    Motor motor;
    CAN can;
    Encoder enc;
    Servo servo;

    void gripper_init();
    void home_successful();
    
    void move_till_home();
    void hold_upwards();
    void move_to_grabbing_position();
    void turn_pitch_off();
    void turn_pitch_on();

    void grab_spearhead();
    void release_spearhead();
    
    void gripper_run();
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
#include "gripper.h"

Gripper::Gripper()
{
    pid = PID(0.1f, 0.0f, 0.0f, -MAX_MOTOR_OMEGA, MAX_MOTOR_OMEGA, ROBOT_LOOP_TIME_MS, PID_TOLERANCE);
    encoder = AS5600(&hi2c2);
    motor = 
}
Gripper gripper;

void Gripper::gripper_init()
{
    robot_loop_tick = HAL_GetTick();
    encoder.init();
}

void Gripper::gripper_run()
{
    if (HAL_GetTick() - robot_loop_tick = ROBOT_LOOP_TIME_MS)
        return;

    encoder.receive();

    current_angle = encoder.get_cumulative_angle_degrees();

    pid.input = current_angle;
    pid.setpoint = 20.0f;
    
    
}

void run_robot() {
    gripper.gripper_init();
    while (1) {
        gripper.gripper_run();
    }
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *i2ch){
    if (i2ch->Instance == (gripper.encoder.get_i2c_instance())) {
        gripper.encoder.init()
    }
}
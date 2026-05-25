#include "gripper.h"

Gripper::Gripper()
{
    pid = PID(0.1f, 0.0f, 0.0f, -MAX_MOTOR_OMEGA, MAX_MOTOR_OMEGA, ROBOT_LOOP_TIME_MS, PID_TOLERANCE);
    encoder = AS5600(&hi2c2);
    motor = Motor(&htim2, TIM_CHANNEL_1, GPIOA, GPIO_PIN_1, false, false);
    can = CAN(&hcan, 4, 0x7FF, false, 8, 8);
};
Gripper gripper;

void Gripper::gripper_init()
{
    robot_loop_tick = HAL_GetTick();
    encoder.init();
}

void Gripper::gripper_run()
{
    if (HAL_GetTick() - robot_loop_tick <= ROBOT_LOOP_TIME_MS)
        return;
    robot_loop_tick = HAL_GetTick();
    encoder.receive();
    current_angle = encoder.get_cumulative_angle_degrees();
    pid.input = current_angle;
    if (can.get_received_data(frame))
    {
        uint8_t response_frame[8] = {0};
        uint16_t angle_uint = float_to_uint(current_angle, -12.5f, 12.5f, 16);
        response_frame[0] = (angle_uint >> 8) & 0xFF;
        response_frame[1] = angle_uint & 0xFF;
        gripper.pid.setpoint = gripper.uint_to_float(frame.data[0], -12.5f, 12.5f, 16);
        gripper.can.transmit(frame.id, frame.is_ext,response_frame);
    }

    if (pid.compute())
    {
        motor.set_speed((pid.output / MAX_MOTOR_OMEGA) * MAX_MOTOR_PWM);
    }
}
float Gripper::uint_to_float(uint32_t x_int, float xmin, float xmax, uint8_t bits)
{
    float span = xmax - xmin;
    return ((float)x_int) * span / ((float)((1 << bits) - 1)) + xmin;
}

uint32_t Gripper::float_to_uint(float x, float xmin, float xmax, uint8_t bits)
{
    float span = xmax - xmin;
    if (x < xmin) x = xmin;
    if (x > xmax) x = xmax;
    return (uint32_t)((x - xmin) * ((float)((1 << bits) - 1)) / span);
}

void run_robot()
{
    gripper.gripper_init();
    while (1)
    {
        gripper.gripper_run();
    }
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *i2ch)
{
    if (i2ch->Instance == (gripper.encoder.get_i2c_instance()))
    {
        gripper.encoder.init();
    }
}

void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan->Instance == gripper.can.get_can_instance())
    {
        gripper.can.process_receive_callback();
    }
}

void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan->Instance == gripper.can.get_can_instance())
    {
        gripper.can.process_transmit_callback();
    }
}
void HAL_CAN_TxMailbox1CompleteCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan->Instance == gripper.can.get_can_instance())
    {
        gripper.can.process_transmit_callback();
    }
}
void HAL_CAN_TxMailbox2CompleteCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan->Instance == gripper.can.get_can_instance())
    {
        gripper.can.process_transmit_callback();
    }
}

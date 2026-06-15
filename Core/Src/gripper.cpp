#include "gripper.h"
CANFrame frame;

Gripper::Gripper()
{
    pid = PID(KP_VAL, 0.0f, KD_VAL, -MAX_MOTOR_OMEGA, MAX_MOTOR_OMEGA, ROBOT_LOOP_TIME_MS, PID_TOLERANCE);
    enc = Encoder(&ENC1_TIMER, ENC_CPR, ROBOT_LOOP_TIME_MS);
    motor = Motor(&M1_TIM, M1_TIM_CHANNEL, D2_GPIO_Port, D2_Pin, false, false);
    can = CAN(&hcan, 9, 0x7FF, false, 8, 8);
    servo = Servo(&htim3, TIM_CHANNEL_2, 0.0, -50.0f, 50.0f);
};
Gripper gripper;

void Gripper::gripper_init()
{
    robot_loop_tick = HAL_GetTick();
    timer_1 = HAL_GetTick();

    enc.init();
    can.init();
    pid.init();
    motor.init();
    servo.init();

    gripper_state = GripperState::UNKNOWN;

    HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED3_GPIO_Port, LED3_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED4_GPIO_Port, LED4_Pin, GPIO_PIN_RESET);

    // Open to grab 5.85
    // Grab 5.15f
    // Grab 5.25f
}

void Gripper::home_successful()
{
    motor.set_speed(0.0f);
    homed = true;
    enc.reset_encoder_count();
    homed_encoder_count = enc.get_count_aggregate();
    pid.setpoint = (float)homed_encoder_count;
}

void Gripper::move_till_home()
{
    // motor.set_speed(HOMING_SPEED);
    return;
}

void Gripper::hold_upwards()
{
    pid.setpoint = homed_encoder_count - (ENC_CPR / 2.0f);
}

void Gripper::move_to_grabbing_position()
{
    pid.setpoint = homed_encoder_count - (ENC_CPR * 4.0f / 6.0f);
}

void Gripper::grab_spearhead()
{
    servo.set_pose(30.0f);
}

void Gripper::release_spearhead()
{
    servo.set_pose(0.0f);
}

void Gripper::gripper_run()
{
    if (HAL_GetTick() - robot_loop_tick <= ROBOT_LOOP_TIME_MS)
        return;
    robot_loop_tick = HAL_GetTick();


    // if (!homed)
    // {
    //     pid.setpoint = homed_encoder_count;
    //     homed = true;
    //     // move_till_home();
    //     return;
    // }

    /* Get Encoder count*/
    enc.reset_encoder_count();
    encoder_count = enc.get_count_aggregate();
    pid.input = (float)encoder_count;

    /* Data RX-TX from CAN Bus */

    if (can.get_received_data(frame))
    {
        if (memcmp(frame.data, ENTER_MIT, 8) == 0)
        {
            ACTUATION_ON = true;
            HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_SET);
        }
        else if (memcmp(frame.data, EXIT_MIT, 8) == 0)
        {
            ACTUATION_ON = false;
        }

        if (!ACTUATION_ON)
        {
            return;
        }

        /* Recieved frame parsing */
        // Byte  0-1: Desired angle (uint16_t, scaled to -12.5 to 12.5 degrees)
        // Byte 2 and high 4 bits of byte 3: Velocity (uint16_t, scaled to -30 to 30)
        // Byte 3 low 4 bits and byte 4: Kp (uint16_t, scaled to 0 to 30)
        // Byte 5 and high 4 bits of byte 6: Kd (uint16_t, scaled to 0 to 30)
        // Byte 6 low 4 bits and byte 7: Torque limit (uint16_t, scaled -18 Nm to 18 Nm)

        uint16_t temp_var = ((uint16_t)frame.data[0] << 8) | frame.data[1];

        if (temp_var > 0.0f && temp_var < 1.0f)
            move_till_home();
        else if (temp_var >= 1.0f && temp_var < 2.0f)
            hold_upwards();
        else if (temp_var >= 2.0f && temp_var < 3.0f)
            move_to_grabbing_position();
        else if (temp_var >= 3.0f && temp_var < 4.0f)
            RELEASE_PID = true;
        else if (temp_var >= 4.0f && temp_var < 5.0f)
            RELEASE_PID = false;

        else if (temp_var >= 10.0f && temp_var < 11.0f)
            grab_spearhead();
        else if (temp_var >= 11.0f && temp_var < 12.0f)
            release_spearhead();

        /* Transmission frame packing */
        // Byte 0: Motor ID
        // Byte 1-2: Current angle (uint16_t, scaled to -12.5 to 12.5 degrees)
        // Byte 3-4: Velocity (uint16_t, scaled to -30 to 30 rad/s)
        // Byte 4-5: Torque (uint16_t, scaled to -18 to 18 Nm)
        // Byte 6 : Temperature (uint8_t)
        // Byte 7 : Error Code (uint8_t)

        uint8_t response_frame[CAN_MAX_DATA_SIZE] = {0};

        current_angle = (encoder_count / ENC_CPR) * 2.0f * M_PI;
        temp_var = float_to_uint(current_angle, -12.5, 12.5, 16);

        response_frame[1] = (temp_var >> 8) & 0xFF;
        response_frame[2] = temp_var & 0xFF;

        can.transmit(frame.id, frame.is_ext, response_frame);
    }

    /* Implement PID and Actuate motor*/
    if (!RELEASE_PID && pid.compute())
        motor.set_speed((pid.output / MAX_MOTOR_OMEGA) * MAX_MOTOR_PWM);
    else
        motor.set_speed(0.0f);

    // /* Change PID Values if is in tolerable range*/
    if (pid.is_allowable_error)
        pid.setTunings(KP_VAL, KI_VAL, KD_VAL);
    else
        pid.setTunings(KP_VAL, 0.0f, KD_VAL);

}

float Gripper::uint_to_float(uint32_t x_int, float xmin, float xmax, uint8_t bits)
{
    float span = xmax - xmin;
    return ((float)x_int) * span / ((float)((1 << bits) - 1)) + xmin;
}

uint32_t Gripper::float_to_uint(float x, float xmin, float xmax, uint8_t bits)
{
    float span = xmax - xmin;
    if (x < xmin)
        x = xmin;
    if (x > xmax)
        x = xmax;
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

void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    static uint32_t blink_count = 0;
    if (hcan->Instance == gripper.can.get_can_instance())
    {
        if (blink_count > 2)
        {
            HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
            blink_count = 0;
        }
        blink_count++;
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

#include "gripper.h"

Gripper::Gripper()
{
    pid = PID(KP_VAL, 0.0f, KD_VAL, -MAX_MOTOR_OMEGA, MAX_MOTOR_OMEGA, ROBOT_LOOP_TIME_MS, PID_TOLERANCE);
    enc = Encoder(&ENC1_TIMER, 2475, ROBOT_LOOP_TIME_MS);
    motor = Motor(&M1_TIM, M1_TIM_CHANNEL, D2_GPIO_Port, D2_Pin, false, false);
    can = CAN(&hcan, 67, 0x7FF, false, 8, 8);
    servo = Servo(&htim3, TIM_CHANNEL_2, 0.0, -50.0f, 50.0f);
};
Gripper gripper;

void Gripper::gripper_init()
{
    robot_loop_tick = HAL_GetTick();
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
    motor.set_speed(HOMING_SPEED);
}

void Gripper::hold_upwards()
{
    // pid.setpoint = homed_encoder_count - 200.0f;
    pid.setpoint = homed_encoder_count - 1237.5f;
}

void Gripper::move_to_grabbing_position()
{
    pid.setpoint = homed_encoder_count - 1700.0f;
    // pid.setpoint = homed_encoder_count - 1856.25f;
}

void Gripper::turn_pitch_off()
{
    pid.setpoint = homed_encoder_count - 1700.0f;
    // pid.setpoint = homed_encoder_count - 1856.25f;
}

void Gripper::turn_pitch_on()
{
    pid.setpoint = homed_encoder_count - 1700.0f;
    // pid.setpoint = homed_encoder_count - 1856.25f;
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

    if (!homed)
    {
        pid.setpoint = homed_encoder_count;
        homed = true;
        // move_till_home();
        return;
    }

    robot_loop_tick = HAL_GetTick();

    if (HAL_GetTick() > 2000){
        HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(LED3_GPIO_Port, LED3_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(LED4_GPIO_Port, LED4_Pin, GPIO_PIN_SET);
        move_to_grabbing_position();
        // motor.set_speed(0.5f);
    }

    if (pid.is_allowable_error){
        pid.setTunings(KP_VAL, KI_VAL, KD_VAL);
    }
    else {
        pid.setTunings(KP_VAL, 0.0f, KD_VAL);
    }

    enc.reset_encoder_count();
    encoder_count = enc.get_count_aggregate();

    pid.input = (float)encoder_count;

    if (pid.compute())
    {
        motor.set_speed((pid.output / MAX_MOTOR_OMEGA) * MAX_MOTOR_PWM);
    }
    else
    {
        motor.set_speed(0.0f);
    }

    if (can.get_received_data(frame))
    {
        uint8_t response_frame[CAN_MAX_DATA_SIZE] = {0};

        // Response frame packing
        uint16_t temp_var = (uint16_t) gripper_state;

        response_frame[1] = (temp_var >> 8) & 0xFF;
        response_frame[2] = temp_var & 0xFF;
        
        // Transmission frame parsing
        temp_var = ((uint16_t)frame.data[0] << 8) | frame.data[1];
        if(temp_var>0.0f && temp_var <1.0f)
            move_till_home();
        else if(temp_var>=1.0f && temp_var <2.0f)
            hold_upwards();
        else if(temp_var>=2.0f && temp_var <3.0f)
            move_to_grabbing_position();
        else if(temp_var>=3.0f && temp_var <4.0f)
            turn_pitch_off();
        else if(temp_var>=4.0f && temp_var <5.0f)
            turn_pitch_on();
        
        else if(temp_var>=10.0f && temp_var <11.0f)
            grab_spearhead();
        else if(temp_var>=11.0f && temp_var <12.0f)
            release_spearhead();
            

            

        can.transmit(frame.id, frame.is_ext, response_frame);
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


#include "gripper.h"

Gripper::Gripper()
{
    pid = PID(35.0f, 0.0f, 0.0f, -MAX_MOTOR_OMEGA, MAX_MOTOR_OMEGA, ROBOT_LOOP_TIME_MS, PID_TOLERANCE);
    encoder = AS5600(&hi2c1);
    motor = Motor(&htim1, TIM_CHANNEL_3, GPIOA, GPIO_PIN_9, false, false);
    can = CAN(&hcan, 5, 0x7FF, false, 8, 8);
};
Gripper gripper;

void Gripper::gripper_init()
{
    robot_loop_tick = HAL_GetTick();
    encoder.init();
    can.init();
    pid.init();
    motor.init();
    pid.setpoint = 5.85f;
    //Open to grab 5.85
    //Grab 5.15f
    //Grab 5.25f

}

void Gripper::gripper_run()
{
    if (HAL_GetTick() - robot_loop_tick <= ROBOT_LOOP_TIME_MS)
        return;
    robot_loop_tick = HAL_GetTick();

    if (can.get_received_data(frame))
    {
        uint8_t response_frame[CAN_MAX_DATA_SIZE] = {0};
        
        // Response frame packing
        uint16_t temp_angle = float_to_uint(current_angle, -12.5f, 12.5f, 16);
        response_frame[1] = (temp_angle >> 8) & 0xFF;
        response_frame[2] = temp_angle & 0xFF;
        
        // Transmission frame parsing
        temp_angle = ((uint16_t)frame.data[0] << 8) | frame.data[1];
        if(temp_angle>0.0f && temp_angle <1.0f)
            pid.setpoint = 5.85f;
        else if(temp_angle>=1.0f && temp_angle <2.0f)
            pid.setpoint = 5.25f;
        else if(temp_angle>=2.0f && temp_angle <3.0f)
            pid.setpoint = 5.15f;

        can.transmit(frame.id, frame.is_ext, response_frame);
    }

    if (encoder.receive())
    {
        encoder_fail_count = 0;
        current_angle = encoder.get_angle_radians();
        pid.input = current_angle;
        if (pid.compute())
        {
            motor.set_speed((pid.output / MAX_MOTOR_OMEGA) * MAX_MOTOR_PWM);
        }
    }

    else
    {
        encoder_fail_count++;

        if (encoder_fail_count >= 10)
        {
            motor.set_speed(0.0f);
            recover_i2c();
            encoder_fail_count = 0;
        }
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

void Gripper::recover_i2c()
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;

    // Configure SCL
    GPIO_InitStruct.Pin = GPIO_PIN_6;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    // Configure SDA 
    GPIO_InitStruct.Pin = GPIO_PIN_7;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    for (int i = 0; i < 9; i++)
    {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
        HAL_Delay(1);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
        HAL_Delay(1);
        if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) == GPIO_PIN_SET)
            break;
    }

    // Generate STOP condition: SCL high, then SDA low->high
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);
    HAL_Delay(1);

    HAL_I2C_Init(&hi2c1);
    encoder.init();
    pid.setpoint = current_angle;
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

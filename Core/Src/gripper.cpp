#include "gripper.h"
CANFrame frame;

Gripper::Gripper()
{
    can = CAN(&hcan, 9, 0x7FF, false, 8, 8);
    // serv1 = Servo(&htim4, TIM_CHANNEL_1, 0.0, -50.0f, 50.0f);
    serv2 = Servo(&htim4, TIM_CHANNEL_4, 0.0, -50.0f, 50.0f);
};
Gripper gripper;

void Gripper::gripper_init()
{
    robot_loop_tick = HAL_GetTick();
    timer_1 = HAL_GetTick();
    counter_1 = 0;

    can.init();
    // serv1.init();
    serv2.init();

    // gripper_state = GripperState::UNKNOWN;

    HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED3_GPIO_Port, LED3_Pin, GPIO_PIN_RESET);
}

float Gripper::process_prox_data()
{
    float data = 0.0f;

    prox_data[0] = (uint8_t)(!HAL_GPIO_ReadPin(prox1_GPIO_Port, prox1_Pin));
    prox_data[1] = (uint8_t)(!HAL_GPIO_ReadPin(prox2_GPIO_Port, prox2_Pin));
    prox_data[2] = (uint8_t)(!HAL_GPIO_ReadPin(prox3_GPIO_Port, prox3_Pin));

    if (prox_data[0] == (uint8_t)1)
    {
        data += 1.0f;
    };
    if (prox_data[1] == (uint8_t)1)
    {
        data += 2.0f;
    };
    if (prox_data[2] == (uint8_t)1)
    {
        data += 4.0f;
    };

    return data;
}

void Gripper::grab_test()
{
    static bool grab = true;

    if (grab && (HAL_GetTick() - timer_1 >= 2000))
    {
        grab_spearhead();
        timer_1 = HAL_GetTick();
        grab = false;
    }

    if (!grab && (HAL_GetTick() - timer_1 >= 2000))
    {
        release_spearhead();
        timer_1 = HAL_GetTick();
        grab = true;
    }
}

void Gripper::grab_spearhead()
{
    serv2.set_pose(45.0f);
    // serv2.set_pose(46.0f);
    HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_SET);
}

void Gripper::release_spearhead()
{
    serv2.set_pose(0.0f);
    HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_RESET);
}

void Gripper::gripper_run()
{
    if (HAL_GetTick() - robot_loop_tick <= ROBOT_LOOP_TIME_MS)
        return;
    robot_loop_tick = HAL_GetTick();

    // if (HAL_GPIO_ReadPin(prox1_GPIO_Port, prox1_Pin))
    // {
    //     grab_spearhead();
    // }
    // else
    // {
    //     release_spearhead();
    // }


    /* Data RX-TX from CAN Bus */
    if (can.get_received_data(frame))
    {
        // RECEPTION CHECK
        if (counter_1++ >= 3)
        {
            HAL_GPIO_TogglePin(LED1_GPIO_Port, LED1_Pin);
            counter_1 = 0;
        }

        if (memcmp(frame.data, ENTER_MIT, 8) == 0)
        {
            ACTUATION_ON = true;
            HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_SET);
            // serv2.init();
        }
        else if (memcmp(frame.data, EXIT_MIT, 8) == 0)
        {
            ACTUATION_ON = false;
            HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_RESET);
            // serv2.deinit();
        }

        /* Recieved frame parsing */
        // Byte  0-1: Desired angle (uint16_t, scaled to -12.5 to 12.5 degrees)
        // Byte 2 and high 4 bits of byte 3: Velocity (uint16_t, scaled to -30 to 30)
        // Byte 3 low 4 bits and byte 4: Kp (uint16_t, scaled to 0 to 30)
        // Byte 5 and high 4 bits of byte 6: Kd (uint16_t, scaled to 0 to 30)
        // Byte 6 low 4 bits and byte 7: Torque limit (uint16_t, scaled -18 Nm to 18 Nm)

        temp_var = ((uint16_t)frame.data[0] << 8) | frame.data[1];
        temp = uint_to_float(temp_var, -12.5, 12.5, 16);

        if (temp >= 10.0f && temp < 11.0f)
        {
            grab_spearhead();
        }
        else if (temp >= 11.0f && temp < 12.0f)
        {
            release_spearhead();
        }
        // else if (temp >= 1.0f && temp < 2.0f)
        //     serv2.deinit();

        /* Transmission frame packing */
        // Byte 0: Motor ID
        // Byte 1-2: Current angle (uint16_t, scaled to -12.5 to 12.5 degrees)
        // Byte 3-4: Velocity (uint16_t, scaled to -30 to 30 rad/s)
        // Byte 4-5: Torque (uint16_t, scaled to -18 to 18 Nm)
        // Byte 6 : Temperature (uint8_t)
        // Byte 7 : Error Code (uint8_t)

        uint8_t response_frame[CAN_MAX_DATA_SIZE] = {0};

        temp = process_prox_data();
        temp_var = float_to_uint(temp, -12.5, 12.5, 16);

        response_frame[1] = (temp_var >> 8) & 0xFF;
        response_frame[2] = temp_var & 0xFF;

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

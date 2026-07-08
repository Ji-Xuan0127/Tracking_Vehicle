#include "main.h"
#include "stm32f4xx_hal_gpio.h"
#include "tim.h"

void Move_Forward(int16_t speed)
{
    HAL_GPIO_WritePin(Motor1_Con1_GPIO_Port, Motor1_Con1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(Motor1_Con2_GPIO_Port, Motor1_Con2_Pin, GPIO_PIN_RESET);

  __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, speed);
  __HAL_TIM_SET_COMPARE(&htim11, TIM_CHANNEL_1, speed);
}

void Move_Backward(int16_t speed)
{
    HAL_GPIO_WritePin(Motor1_Con1_GPIO_Port, Motor1_Con1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(Motor1_Con2_GPIO_Port, Motor1_Con2_Pin, GPIO_PIN_SET);

  __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, speed);
  __HAL_TIM_SET_COMPARE(&htim11, TIM_CHANNEL_1, speed);
}

void Turn_Left(int16_t speed)
{
    HAL_GPIO_WritePin(Motor1_Con1_GPIO_Port, Motor1_Con1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(Motor1_Con2_GPIO_Port, Motor1_Con2_Pin, GPIO_PIN_RESET);

  __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, -speed);
  __HAL_TIM_SET_COMPARE(&htim11, TIM_CHANNEL_1, speed);
}

void Turn_Right(int16_t speed)
{
    HAL_GPIO_WritePin(Motor1_Con1_GPIO_Port, Motor1_Con1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(Motor1_Con2_GPIO_Port, Motor1_Con2_Pin, GPIO_PIN_RESET);

  __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, speed);
  __HAL_TIM_SET_COMPARE(&htim11, TIM_CHANNEL_1, -speed);
}

void Set_Speed(int16_t speed1, int16_t speed2)
{
  __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, speed1);
  __HAL_TIM_SET_COMPARE(&htim11, TIM_CHANNEL_1, speed2);
}

/**
 * @brief  Bidirectional speed set — negative speed reverses the motor.
 * @param  speed1  Motor1 (left) speed: positive=forward, negative=backward
 * @param  speed2  Motor2 (right) speed: positive=forward, negative=backward
 *                 Values are clamped to [-MOTOR_PWM_MAX, MOTOR_PWM_MAX].
 */
void Set_Speed_Bidir(int32_t speed1, int32_t speed2)
{
  /* --- Motor 1 (left) --- */
  if (speed1 >= 0) {
    HAL_GPIO_WritePin(Motor1_Con1_GPIO_Port, Motor1_Con1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(Motor1_Con2_GPIO_Port, Motor1_Con2_Pin, GPIO_PIN_RESET);
    if (speed1 > MOTOR_PWM_MAX) speed1 = MOTOR_PWM_MAX;
  } else {
    HAL_GPIO_WritePin(Motor1_Con1_GPIO_Port, Motor1_Con1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(Motor1_Con2_GPIO_Port, Motor1_Con2_Pin, GPIO_PIN_SET);
    speed1 = -speed1;
    if (speed1 > MOTOR_PWM_MAX) speed1 = MOTOR_PWM_MAX;
  }
  __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, (uint32_t)speed1);

  /* --- Motor 2 (right) --- */
  if (speed2 >= 0) {
    HAL_GPIO_WritePin(Motor2_Con1_GPIO_Port, Motor2_Con1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(Motor2_Con2_GPIO_Port, Motor2_Con2_Pin, GPIO_PIN_RESET);
    if (speed2 > MOTOR_PWM_MAX) speed2 = MOTOR_PWM_MAX;
  } else {
    HAL_GPIO_WritePin(Motor2_Con1_GPIO_Port, Motor2_Con1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(Motor2_Con2_GPIO_Port, Motor2_Con2_Pin, GPIO_PIN_SET);
    speed2 = -speed2;
    if (speed2 > MOTOR_PWM_MAX) speed2 = MOTOR_PWM_MAX;
  }
  __HAL_TIM_SET_COMPARE(&htim11, TIM_CHANNEL_1, (uint32_t)speed2);
}

void Stop_Motor(void)
{
  __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, 0);
  __HAL_TIM_SET_COMPARE(&htim11, TIM_CHANNEL_1, 0);
}

void Start_Motor(void)
{
  HAL_GPIO_WritePin(Motor1_Con1_GPIO_Port, Motor1_Con1_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(Motor1_Con2_GPIO_Port, Motor1_Con2_Pin, GPIO_PIN_RESET);

  HAL_GPIO_WritePin(Motor2_Con1_GPIO_Port, Motor2_Con1_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(Motor2_Con2_GPIO_Port, Motor2_Con2_Pin, GPIO_PIN_RESET);
}

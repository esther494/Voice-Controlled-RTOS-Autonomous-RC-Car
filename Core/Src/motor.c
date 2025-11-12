/*
 * motor.c
 *
 *  Created on: Nov 6, 2025
 *      Author: esthe
 */
#include "motor.h"

void motorForwardDirection(void)
{
  HAL_GPIO_WritePin(MOTOR_LEFT_IN1_PORT, MOTOR_LEFT_IN1_PIN, 0);  // Motor1
  HAL_GPIO_WritePin(MOTOR_LEFT_IN2_PORT, MOTOR_LEFT_IN2_PIN, 1);

  HAL_GPIO_WritePin(MOTOR_RIGHT_IN1_PORT, MOTOR_RIGHT_IN1_PIN, 0);   // Motor2
  HAL_GPIO_WritePin(MOTOR_RIGHT_IN2_PORT, MOTOR_RIGHT_IN2_PIN, 1);
}

void motorForward(Motor_HandleTypeDef *motor)
{
  motorForwardDirection();
  __HAL_TIM_SET_COMPARE(motor->htim, motor->channelL, (uint32_t)motor->pid_left->output);  // Motor1
  __HAL_TIM_SET_COMPARE(motor->htim, motor->channelR, (uint32_t)motor->pid_right->output);  // Motor2
}

void motorStop(Motor_HandleTypeDef *motor) {
  __HAL_TIM_SET_COMPARE(motor->htim, motor->channelL, 0);  // Motor1
  __HAL_TIM_SET_COMPARE(motor->htim, motor->channelR, 0);  // Motor2
}

void motorForwardPulses(Motor_HandleTypeDef *motor, int pulses, volatile int* pulse_counter_left_save, volatile int* pulse_counter_right_save)
{
  while (1) {
    motorForward(motor);
    int avg_pulses = (*pulse_counter_left_save + *pulse_counter_right_save)/2;
    if (avg_pulses >= pulses) break;
  }
}

void motorTurnLeft (Motor_HandleTypeDef *motor) {
  HAL_GPIO_WritePin(MOTOR_LEFT_IN1_PORT, MOTOR_LEFT_IN1_PIN, 0);  // Motor1
  HAL_GPIO_WritePin(MOTOR_LEFT_IN2_PORT, MOTOR_LEFT_IN2_PIN, 1);
  __HAL_TIM_SET_COMPARE(motor->htim, motor->channelL, 100);  // Motor1
  vTaskDelay(1000);
}

void motorTurnRight (Motor_HandleTypeDef *motor) {
  HAL_GPIO_WritePin(MOTOR_RIGHT_IN1_PORT, MOTOR_RIGHT_IN1_PIN, 0);   // Motor2
  HAL_GPIO_WritePin(MOTOR_RIGHT_IN2_PORT, MOTOR_RIGHT_IN2_PIN, 1);
  __HAL_TIM_SET_COMPARE(motor->htim, motor->channelR, 100);  // Motor2
  vTaskDelay(1000);
}

void PID_update(Motor_HandleTypeDef *motor) {

}

void PID_reset(PID_HandleTypeDef *pid) {
  pid->Kp = 0.5;
  pid->Ki = 0.1;
  pid->Kd = 0;
  pid->integral = 0;
  pid->prev_error = 0;
  pid->output = 0;
}

void PID_setup(Motor_HandleTypeDef *motor)
{
  motorForwardDirection();

  HAL_TIM_Base_Stop_IT(motor->htimPID);
  PID_reset(motor->pid_left);
  PID_reset(motor->pid_right);
  HAL_TIM_Base_Start_IT(motor->htimPID); // start the PID
}

void delay (TIM_HandleTypeDef *htim, uint16_t time)
{
  __HAL_TIM_SET_COUNTER(htim, 0);
  while (__HAL_TIM_GET_COUNTER(htim) < time);
}

void ReadUltrasonic (UltrasonicServo_HandleTypeDef *avoidanceModule)
{
  HAL_GPIO_WritePin(TRIG_PORT, TRIG_PIN, GPIO_PIN_SET);
  HAL_Delay(10);  // 10 us
  HAL_GPIO_WritePin(TRIG_PORT, TRIG_PIN, GPIO_PIN_RESET);
  __HAL_TIM_ENABLE_IT(avoidanceModule->htimUltrasonic, avoidanceModule->channelUltrasonic);
}

void servoSweep (UltrasonicServo_HandleTypeDef *avoidanceModule, uint8_t* left, uint8_t* right, int frontDistance) {
  __HAL_TIM_SET_COMPARE(avoidanceModule->htimServo, avoidanceModule->channelServo, 1300); // center
  HAL_Delay(500);

  __HAL_TIM_SET_COMPARE(avoidanceModule->htimServo, avoidanceModule->channelServo, 500); // right
  HAL_Delay(800);

  ReadUltrasonic(avoidanceModule);
  *right = frontDistance;

  __HAL_TIM_SET_COMPARE(avoidanceModule->htimServo, avoidanceModule->channelServo, 1300); // center
  HAL_Delay(500);

  __HAL_TIM_SET_COMPARE(avoidanceModule->htimServo, avoidanceModule->channelServo, 2300); // left
  HAL_Delay(800);

  ReadUltrasonic(avoidanceModule);
  *left = frontDistance;

  __HAL_TIM_SET_COMPARE(avoidanceModule->htimServo, avoidanceModule->channelServo, 1300); // center
  HAL_Delay(200);
}

void avoidTurnLeft (Motor_HandleTypeDef *motor, volatile int *pulse_counter_left_save, volatile int *pulse_counter_right_save) {
  // 1. turn left
  motorTurnLeft(motor);

  // 2. move forward until right (connected to PC0) becomes 0
  pulse_counter_left_save = 0;
  pulse_counter_right_save = 0;
  PID_setup(motor);
  while (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_0)) {
    motorForward(motor);
  }
  volatile int revs_left = *pulse_counter_left_save;
  volatile int revs_right = *pulse_counter_right_save;
  int revs_avg = (revs_left + revs_right) / 2;

  // 3. turn right
  motorTurnRight(motor);

  // 4. move forward until right (connected to PC0) becomes 0
  PID_setup(motor);
  while (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_0)) {
    motorForward(motor);
  }

  // 4. turn right
  motorTurnRight(motor);

  // 5. go back to center
  motorForwardPulses(motor, revs_avg, pulse_counter_left_save, pulse_counter_right_save);

  // 5. turn left
  motorTurnLeft(motor);
}

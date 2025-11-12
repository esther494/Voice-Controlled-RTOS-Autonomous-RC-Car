/*
 * motor.h
 *
 *  Created on: Nov 6, 2025
 *      Author: esthe
 */

#ifndef INC_MOTOR_H_
#define INC_MOTOR_H_

#include "stm32f4xx_hal.h"
#include "cmsis_os.h"

#define MOTOR_LEFT_IN1_PIN GPIO_PIN_11
#define MOTOR_LEFT_IN1_PORT GPIOC
#define MOTOR_LEFT_IN2_PIN GPIO_PIN_10
#define MOTOR_LEFT_IN2_PORT GPIOC
#define MOTOR_RIGHT_IN1_PIN GPIO_PIN_5
#define MOTOR_RIGHT_IN1_PORT GPIOC
#define MOTOR_RIGHT_IN2_PIN GPIO_PIN_4
#define MOTOR_RIGHT_IN2_PORT GPIOC
#define IR_ENCODER_LEFT_PIN GPIO_PIN_3
#define IR_ENCODER_LEFT_PORT GPIOC
#define IR_ENCODER_RIGHT_PIN GPIO_PIN_2
#define IR_ENCODER_RIGHT_PORT GPIOC
#define IR_FRONT_RIGHT_PIN GPIO_PIN_0
#define IR_FRONT_LEFT_PIN GPIO_PIN_1
#define TRIG_PIN GPIO_PIN_14
#define TRIG_PORT GPIOB

typedef struct {
  float Kp, Ki, Kd;
  float integral;
  float prev_error;
  int output;
} PID_HandleTypeDef;

typedef struct {
  PID_HandleTypeDef *pid_left;
  PID_HandleTypeDef *pid_right;
  TIM_HandleTypeDef *htim;
  TIM_HandleTypeDef *htimPID;
  uint32_t channelL;
  uint32_t channelR;
} Motor_HandleTypeDef;

typedef struct {
  TIM_HandleTypeDef *htimServo;
  TIM_HandleTypeDef *htimUltrasonic;
  uint32_t channelServo;
  uint32_t channelUltrasonic;
} UltrasonicServo_HandleTypeDef;

void motorForwardDirection(void);
void motorForward(Motor_HandleTypeDef *motor);
void motorStop(Motor_HandleTypeDef *motor);
void motorForwardPulses(Motor_HandleTypeDef *motor, int pulses, volatile int* pulse_counter_left_save, volatile int* pulse_counter_right_save);
void motorTurnLeft (Motor_HandleTypeDef *motor);
void motorTurnRight (Motor_HandleTypeDef *motor);

void PID_update(Motor_HandleTypeDef *motor);
void PID_reset(PID_HandleTypeDef *pid);
void PID_setup(Motor_HandleTypeDef *motor);

void delay (TIM_HandleTypeDef *htim, uint16_t time);

void ReadUltrasonic (UltrasonicServo_HandleTypeDef *avoidanceModule);
void servoSweep (UltrasonicServo_HandleTypeDef *avoidanceModule, uint8_t* left, uint8_t* right, int frontDistance);
void avoidTurnLeft (Motor_HandleTypeDef *motor, volatile int *pulse_counter_left_save, volatile int *pulse_counter_right_save);

#endif /* INC_MOTOR_H_ */

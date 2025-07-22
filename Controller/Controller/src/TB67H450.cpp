#include "TB67H450.h"

#include <stdlib.h>

#include "Arduino.h"

TB67H450::TB67H450() {}

TB67H450::TB67H450(int8_t motor_in1, int8_t motor_in2, int8_t pwm,
                   int8_t in1_channel, int8_t in2_channel, int8_t pwm_channel) {
  start(motor_in1, motor_in2, pwm, in1_channel, in2_channel, pwm_channel);
}

void TB67H450::start(int8_t motor_in1, int8_t motor_in2, int8_t pwm,
                     int8_t in1_channel, int8_t in2_channel,
                     int8_t pwm_channel) {
  this->motor_in1 = motor_in1;
  this->motor_in2 = motor_in2;
  this->pwm = pwm;
  this->in1_channel = in1_channel;
  this->in2_channel = in2_channel;
  this->pwm_channel = pwm_channel;
}

void TB67H450::init() {
  ledcSetup(this->in1_channel, 10000, 10);
  ledcAttachPin(this->motor_in1, this->in1_channel);
  ledcSetup(this->in2_channel, 10000, 10);
  ledcAttachPin(this->motor_in2, this->in2_channel);
  ledcSetup(this->pwm_channel, 10000, 10);
  ledcAttachPin(this->pwm, this->pwm_channel);
}

void TB67H450::normal(uint16_t speed) {
  // analogWrite(this->motor_in1, speed);
  // analogWrite(this->motor_in2, 0);

  ledcWrite(this->in1_channel, speed);
  ledcWrite(this->in2_channel, 0);
}

void TB67H450::reverse(uint16_t speed) {
  // analogWrite(this->motor_in1, 0);
  // analogWrite(this->motor_in2, speed);
  ledcWrite(this->in1_channel, 0);
  ledcWrite(this->in2_channel, speed);
}


void TB67H450::run(uint16_t speed) {
  // analogWrite(this->motor_in1, 0);
  // analogWrite(this->motor_in2, speed);
  if (speed > 0)
  {
    normal(speed);
  }
  else if (speed < 0)
  {
    reverse(speed);
  }
  else
  {
    stop();
  }
  
}

void TB67H450::stop() {
  // digitalWrite(this->motor_in1, LOW);
  // digitalWrite(this->motor_in2, LOW);
  ledcWrite(this->in1_channel, 0);
  ledcWrite(this->in2_channel, 0);
}

void TB67H450::brake() {
  // digitalWrite(this->motor_in1, HIGH);
  // digitalWrite(this->motor_in2, HIGH);
  ledcWrite(this->in1_channel, 1000);
  ledcWrite(this->in2_channel, 1000);
}

void TB67H450::setTorque(uint16_t torque) { 
  // analogWrite(this->pwm, torque); 
  ledcWrite(this->pwm_channel, torque);
  }

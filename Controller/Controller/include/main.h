#ifndef _MAIN_H
#define _MAIN_H
#include "SimpleSerialShell.h"
#include "TB67H450.h"
#include "SCServo.h"
#include "Servo16.h"
#include "PID.h"

#define BL 14

extern SMS_STS sms_sts;

extern PIDController<float> posPID;
extern PIDController<float> velPID;
void runVelocity(uint32_t id,int16_t volocity);

#endif // !_MAIN_H

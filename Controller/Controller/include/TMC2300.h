#pragma once


#ifndef _TMC2300_H
#define _TMC2300_H

//#include "Arduino.h"
#include "Arduino.h"

#include "TMC2300_Fields.h"
#include "TMC2300_Register.h"

#define TMC_WRITE_BIT 0x80

#define TMC_ADDRESS_MASK 0x7F

#define TMC_DEFAULT_MOTOR 0

//#define TMC_DIRECTION_RIGHT TRUE
//#define TMC_DIRECTION_LEFT FALSE

#define TMC_REGISTER_COUNT 128 // Default register count


void tmc2300_readWriteArray( uint8_t *data, size_t writeLength, size_t readLength);
void tmc2300_writeInt(uint8_t address, int32_t value);
int32_t tmc2300_readInt(uint8_t address);
void tmc2300_current(int currentInt);
void printByte(int32_t var) ;

#endif // !_SHELLFUNC_H

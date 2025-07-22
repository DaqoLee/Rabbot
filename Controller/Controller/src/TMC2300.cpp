#include "TMC2300.h"

#include <stdlib.h>
#include "Arduino.h"
#define TMCSerial Serial1

#define DEBUG
#define DBGSerial Serial


/* This function calculates the CRC from a data buffer
 *
 * Arguments:
 *     uint8_t *data: A pointer to the data that will be CRC'd.
 *     uint32_t bytes: The length of the data buffer.
 *     uint8_t index: The index of the CRC table to be used.
 */
void tmc_CRC8(uint8_t* datagram, uint8_t datagramLength)
{
    int i,j;
    uint8_t* crc = datagram + (datagramLength-1); // CRC located in last byte of message
    uint8_t currentByte;
    *crc = 0;
    for (i=0; i<(datagramLength-1); i++)
    { // Execute for all bytes of a message
        currentByte = datagram[i]; // Retrieve a byte to be sent from Array
        for (j=0; j<8; j++)
        {
            if ((*crc >> 7) ^ (currentByte&0x01)) // update CRC based result of XOR operation
            {
                *crc = (*crc << 1) ^ 0x07;
            }
            else
            {
                *crc = (*crc << 1);
            }
            currentByte = currentByte >> 1;
        } // for CRC bit
    } // for message byte
}

// => UART wrapper
void tmc2300_readWriteArray( uint8_t *data, size_t writeLength, size_t readLength)
{
  TMCSerial.write(data, writeLength);
  TMCSerial.flush(); // Wait for data to get sent. 

  // If no reply data is expected abort here
  if (readLength == 0)
    return;

  // Wait for the reply data to be received
  while (TMCSerial.available() < readLength){
    delay(200);
  }

  // Read the reply data
  TMCSerial.readBytes(data, readLength);

}
// <= UART wrapper

// => CRC wrapper
//extern uint8_t tmc2300_CRC8(uint8_t *data, size_t length);
// <= CRC wrapper

void tmc2300_writeInt(uint8_t address, int32_t value)
{
	uint8_t data[8];

	data[0] = 0x05;
	//data[1] = 3;
  data[1] = 0;
	data[2] = address | TMC_WRITE_BIT;
	data[3] = (value >> 24) & 0xFF;
	data[4] = (value >> 16) & 0xFF;
	data[5] = (value >> 8 ) & 0xFF;
	data[6] = (value      ) & 0xFF;
	tmc_CRC8(data, 8);

	tmc2300_readWriteArray(&data[0], 8, 0);
}

int32_t tmc2300_readInt(uint8_t address)
{
	uint8_t data[8] = { 0 };

	//address = TMC_ADDRESS(address);

	data[0] = 0x05;
	//data[1] = 3;
  data[1] = 0;
	data[2] = address;
	tmc_CRC8(data, 3);

	tmc2300_readWriteArray(data, 4, 8);

	// Byte 0: Sync nibble correct?
	if (data[0] != 0x05) {
    DBGSerial.println("Sync Nibble Fail");
		return 0;
	}
 
	// Byte 1: Master address correct?
	if (data[1] != 0xFF) {
    DBGSerial.println("Master Address Fail");
		return 0;
	}

	// Byte 2: Address correct?
	if (data[2] != address) {
    DBGSerial.println("Address Fail");
		return 0;
	}

	// Byte 7: CRC correct?
	// if (data[7] != tmc_CRC8(data, 7)) {
  //   DBGSerial.println("CRC Fail");
	// 	return 0;
	// }

	return (data[3] << 24) | (data[4] << 16) | (data[5] << 8) | data[6];
}

void printByte(int32_t var) {
  for (int32_t test = 0x8000; test; test >>= 1) {
    Serial.write(var  & test ? '1' : '0');
  }
  Serial.println();
}

void tmc2300_current(int currentInt)   
{    
  Serial.print("New MaxCurrent set: ");    
  Serial.println(currentInt);    
  uint32_t value = 1 << TMC2300_IHOLDDELAY_SHIFT    
                 | ((currentInt << TMC2300_IRUN_SHIFT) & TMC2300_IRUN_MASK)    
                 | 8 << TMC2300_IHOLD_SHIFT;    
  printByte(value);
  tmc2300_writeInt(TMC2300_IHOLD_IRUN, value);  

  Serial.print("IFCNT expect 8?");
  // int32_t result = tmc2300_readInt(TMC2300_IFCNT);
  // printByte(result);

  //tmc2300_writeInt(TMC2300_VACTUAL, 25000);
}   
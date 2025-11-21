#include "stdint.h"

#define CRC8_POLYNOMIAL 0x8C
#define CHAR_BIT 8


uint8_t CRC_Compute8(uint8_t *buffer, uint8_t length);

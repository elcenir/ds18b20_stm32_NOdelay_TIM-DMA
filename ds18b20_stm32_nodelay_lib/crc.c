#include <crc.h>

uint8_t CRC_Compute8(uint8_t *buffer, uint8_t length)
{
    uint8_t shift_reg = 0;
    uint8_t inByte, byteCount, bitCount, mix;

    for (byteCount = 0; byteCount < length; byteCount++)
    {
        inByte = buffer[byteCount];

        for (bitCount = 0; bitCount < CHAR_BIT; bitCount++)
        {
            mix = (shift_reg ^ inByte) & 0x01;
            shift_reg >>= 1;
            if (mix)
            {
            	shift_reg ^= CRC8_POLYNOMIAL;
            }
            inByte >>= 1;
        }
    }

    return shift_reg;
}



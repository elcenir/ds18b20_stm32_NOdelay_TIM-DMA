#pragma once

#include <crc.h>
#include "main.h"

typedef enum{

	GetTMP_RST1   =1,
	GetTMP_CCh1   =2,
	GetTMP_44h    =3,
	GetTMP_RST2   =4,
	GetTMP_CCh2   =5,
	GetTMP_BEh	  =6,
	GetTMP_Read	  =7,
}DS18_GetTMP_Type;

typedef union{
	uint8_t byte[8];
	uint64_t bit;
	struct __attribute__((__packed__)){
		uint16_t tmp;
		uint8_t t_h;
		uint8_t t_l;
		uint8_t config;
		uint8_t r1;
		uint8_t r2;
		uint8_t r3;
	}str;
}ds18_scratchpad_type;


void ds18_init(void);








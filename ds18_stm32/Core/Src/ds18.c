/*
 * this software is for running DS18B20 with stm32f103c8 without delay by using timer
 * PB4 and PB6 and sensor data pin are connected together and pulled up with 1K resistor
 *
 *
 * Attention :
 * this file contains the IRQ_Handler functions for TIM3_UP and DMA1_CH7 interrupts
 * this software uses these: TIM4 , TIM3 , DMA1_CH7 , DMA1_CH5 , PB6 and PB8
 * you can add these files to your project with HAL .
 * this file requires crc.c and crc.h files to function
 *
 * launch :
 * 1.include ds18.h in main.c
 * 2.call ds18_init() in main function
 * 3.temperature is going to be stored in a global variables named ds18_temp
 *
 *
 * Licenses : CC BY-NC
 * elcen.ir
 *
 */

#include <ds18.h>
#include "string.h"
#include "stdio.h"

//this is where tempreture is stored
float ds18_temp;


#define __IDLE	(uint16_t)0
#define __1 (uint16_t)10
#define __0	(uint16_t)70


static uint16_t SkipRom_CCh[]       ={__0,__0,__1,__1,__0,__0,__1,__1,__IDLE};
static uint16_t ConvertT_44h[]      ={__0,__0,__1,__0,__0,__0,__1,__0,__IDLE};
static uint16_t ReadScratchpad_BEh[]={__0,__1,__1,__1,__1,__1,__0,__1,__IDLE};
static uint16_t * DS18_CMD;
static uint16_t CCR1[73];
static uint32_t ds18_damage,ds18_total;
static ds18_scratchpad_type ds18_data;
static uint8_t ds18_crc;
static DS18_GetTMP_Type ds18_status;




void ds18_init(void){

	RCC->APB2ENR |= RCC_APB2ENR_IOPBEN;

	//PB8 for writing to bus
	GPIOB->CRH &= ~(GPIO_CRH_MODE8|GPIO_CRH_CNF8);
	GPIOB->CRH |= (GPIO_CRH_MODE8_1|GPIO_CRH_CNF8_1);

	//PB6 for reading bus
	GPIOB->CRL &= ~(GPIO_CRL_CNF6|GPIO_CRL_MODE6);
	GPIOB->CRL |= GPIO_CRL_CNF6_0;

	//TIM4 for sending and receiving pulses
	RCC->APB1ENR |= RCC_APB1ENR_TIM4EN;

	TIM4->CR1 &= ~(TIM_CR1_CMS|TIM_CR1_DIR);
	TIM4->CR1 |= TIM_CR1_ARPE;

	TIM4->ARR = (uint16_t)79;
	TIM4->PSC = (uint16_t)71;

	//TIM4 ch3 in PWM for writing to bus
	TIM4->CCMR2 |= TIM_CCMR2_CC3S;
	TIM4->CCMR2 |= TIM_CCMR2_OC3PE;
	TIM4->CCMR2 &= ~TIM_CCMR2_CC3S;
	TIM4->CCMR2 |= TIM_CCMR2_OC3M;
	TIM4->CCER  |= TIM_CCER_CC3P;

	//TIM4 ch1 in input capture for capturing rising edges
	TIM4->CCMR1 &= ~TIM_CCMR1_CC1S;
	TIM4->CCMR1 |= TIM_CCMR1_CC1S_0;
	TIM4->CCER &= ~TIM_CCER_CC1P;

	TIM4->CCER |= (TIM_CCER_CC1E|TIM_CCER_CC3E);

	//DMA1
	RCC->AHBENR |= RCC_AHBENR_DMA1EN;

	//DMA1_CH7 - request from TIM4_UP
	TIM4->DIER |= TIM_DIER_UDE;

	DMA1_Channel7->CMAR =  (uint32_t)CCR1;
	DMA1_Channel7->CPAR = (uint32_t)&TIM4->CCR1;
	DMA1_Channel7->CNDTR = 72;

	DMA1->IFCR = DMA_IFCR_CTCIF7;
	DMA1_Channel7->CCR = 0x0U;
	DMA1_Channel7->CCR |= (DMA_CCR_MINC|DMA_CCR_PSIZE_0|DMA_CCR_MSIZE_0|DMA_CCR_TCIE);


	uint32_t PG= NVIC_GetPriorityGrouping();
	NVIC_SetPriority(DMA1_Channel7_IRQn,NVIC_EncodePriority(PG, 4, 0));
	NVIC_EnableIRQ(DMA1_Channel7_IRQn);

	//DMA1_CH5 - request from TIM4_CC3
	TIM4->DIER |= TIM_DIER_CC3DE;

	DMA1_Channel5->CPAR = (uint32_t)&TIM4->CCR3;
	DMA1_Channel5->CNDTR = 9;

	DMA1_Channel5->CCR = 0x0U;
	DMA1_Channel5->CCR |= (DMA_CCR_MINC|DMA_CCR_PSIZE_0|DMA_CCR_MSIZE_0|DMA_CCR_DIR);


	//TIM3 for interval management
	RCC->APB1ENR |= RCC_APB1ENR_TIM3EN;

	TIM3->CR1=0;
	TIM3->CR1 |= TIM_CR1_ARPE;

	TIM3->PSC = (uint16_t)7199;
    TIM3->ARR = 14;
	TIM3->EGR = TIM_EGR_UG;

	TIM3->SR = ~TIM_SR_UIF;
	TIM3->DIER |= TIM_DIER_UIE;

	NVIC_SetPriority(TIM3_IRQn,NVIC_EncodePriority(PG,5, 0));
	NVIC_EnableIRQ(TIM3_IRQn);

	ds18_status =  GetTMP_RST1;

	TIM3->CR1 |= TIM_CR1_CEN;

}

/*
 * there are three kinds of Operation that MCU has to be able to do
 *
 * 1. sending reset pulse
 * 2. sending 8bit commands
 * 3. receiving 72bits
 *
 * these are three functions that configure timer and DMA to start the three tasks.
 *
 */


void DS18_ResetPulse(void){

	TIM4->CR1 &= ~TIM_CR1_CEN;

	TIM4->ARR = (uint16_t)999;
	TIM4->CCR3 = (uint16_t)500;
	TIM4->EGR = TIM_EGR_UG;

	TIM4->CR1 |= TIM_CR1_CEN;

	TIM4->ARR = (uint16_t)79;
	TIM4->CCR3 = 0;
}


void DS18_SendCMD(void){

	TIM4->CR1 &= ~TIM_CR1_CEN;
	DMA1_Channel5->CCR &= ~DMA_CCR_EN;

	DMA1_Channel5->CMAR =  (uint32_t)DS18_CMD;
	DMA1_Channel5->CNDTR = 9;

	DMA1_Channel5->CCR |= DMA_CCR_EN;
	TIM4->CR1 |= TIM_CR1_CEN;
}

void DS18_Recieve(void){

	DMA1_Channel7->CCR &= ~DMA_CCR_EN;
	TIM4->CR1 &= ~TIM_CR1_CEN;

	DMA1_Channel7->CNDTR = 72;

	TIM4->CCR3 = 10;
	TIM4->EGR = TIM_EGR_UG;
	TIM4->DIER &= ~TIM_DIER_UDE;
	TIM4->DIER |= TIM_DIER_UDE;

	DMA1_Channel7->CCR |= DMA_CCR_EN;
	TIM4->CR1 |= TIM_CR1_CEN;
}


/*
 * this is DMA1_CH7 callback function
 * this function is called at the end of receiving 72bits of data from DS18B20
 *
 */

void DS18_dma_ch7_tc_callback(void){
	TIM4->CCR3 = 0;

	DMA1_Channel7->CCR &= ~DMA_CCR_EN;


	for(uint8_t i=0;i<64;i++){
		if(CCR1[i]<15)ds18_data.bit |= (uint64_t)1<<i;}

	for(uint8_t i=64;i<72;i++){
		if(CCR1[i]<15) ds18_crc |= 1<<(i-64);}


	if((ds18_crc == CRC_Compute8(ds18_data.byte,8))&&ds18_crc){
		ds18_temp= (float)ds18_data.str.tmp * 0.0625F;
	}else{ds18_damage++;ds18_temp=1000;}

	// Temperature is calculated right now

	ds18_data.bit =0;
	ds18_crc=0;
	ds18_total++;
}

/*
 * this is TIM3 update interrupt callback function,
 * we use functions like this when we want to perform tasks at irregular time intervals,
 * every time this function is called , new value is written in TIM3->ARR and
 * we specify the duration of next time interval,
 * we are able to do this, because ARPE bit is set.
 *
 */

void ds18_gettmp(void){

	switch(ds18_status){

	case GetTMP_RST1:
		ds18_status = GetTMP_CCh1;
        TIM3->ARR = 9;
		DS18_ResetPulse();
		break;

	case GetTMP_CCh1:
		ds18_status = GetTMP_44h;
        TIM3->ARR = 8000;
        DS18_CMD = (uint16_t *)SkipRom_CCh;
        DS18_SendCMD();

		break;

	case GetTMP_44h:
		ds18_status = GetTMP_RST2;
        TIM3->ARR = 14;
        DS18_CMD = (uint16_t *)ConvertT_44h;
        DS18_SendCMD();

		break;


	case GetTMP_RST2:
		ds18_status =  GetTMP_CCh2;
        TIM3->ARR = 9;
		DS18_ResetPulse();

		break;


	case GetTMP_CCh2:
		ds18_status =  GetTMP_BEh;
        TIM3->ARR = 9;
        DS18_CMD = (uint16_t *)SkipRom_CCh ;
        DS18_SendCMD();

		break;


	case GetTMP_BEh:
		ds18_status = GetTMP_Read;
        TIM3->ARR = 10000;
        DS18_CMD = (uint16_t *)ReadScratchpad_BEh;
        DS18_SendCMD();

		break;


	case GetTMP_Read:
		ds18_status =  GetTMP_RST1;
        TIM3->ARR = 14;
		DS18_Recieve();

		break;

	default :
	break;

	}

}

/*
 * these are IRQ_Handler functions for TIM3 update and DMA1_CH7 interrupt
 * these function address's are written in interrupt vector table in start up file.
 * in HAL library these functions are written in it.c file
 *
 * IRQHandler functions are first functions that are called after an interrupt is happened
 * they do these:
 *
 * 1.finding interrupt request
 * 2.clearing interrupt request flag
 * 3.calling callback function
 *
 */

void TIM3_IRQHandler(void){

	if( (TIM3->SR & TIM_SR_UIF)   && (TIM3->DIER & TIM_DIER_UIE) ){
		TIM3->SR = ~TIM_SR_UIF;
		ds18_gettmp();}

}


void DMA1_Channel7_IRQHandler(void){

 	if( (DMA1->ISR & DMA_ISR_TCIF7) && (DMA1_Channel7->CCR & DMA_CCR_TCIE) ){
 			DMA1->IFCR = DMA_IFCR_CTCIF7;
 			DS18_dma_ch7_tc_callback();}

}



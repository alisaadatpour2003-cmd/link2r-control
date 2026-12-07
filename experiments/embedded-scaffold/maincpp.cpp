/*
 * maincpp.cpp
 *
 *  Created on: Oct 26, 2025
 *      Author: Aryan
 */

#include <armath.h>
#include <control.h>
#include "isr.h"

extern "C" {
#include "main.h"
#include "adc.h"
#include "dma.h"
#include "memorymap.h"
#include "opamp.h"
#include "tim.h"
#include "usb_device.h"
#include "gpio.h"
}

#include "peripheral.h"

LED led1(GPIOA,GPIO_PIN_1);
Opamp opamp1(hopamp1);
Opamp opamp2(hopamp2);
Encoder encoder(htim2);

volatile int cnt1,cnt2,cnt3,debug1;
volatile uint32_t tim1_flag_recorder = 0;


__attribute__((section(".dma_buffer"), aligned(32)))
int volatile dma_buf_1[2*20]; // 32 KB (32-bit samples)
ADC<2,20> adc1(hadc1, dma_buf_1);

void adc1DmaIsr(void){
    adc1.dmaIsr();
    debug1=dma_buf_1[0]*20;
}

__attribute__((section(".dma_buffer"), aligned(32)))
int volatile dma_buf_2[2*12]; // 32 KB (32-bit samples)
ADC<2,12> adc2(hadc2, dma_buf_2);

void adc2DmaIsr(void){
    adc2.dmaIsr();
}

__attribute__((section(".dma_buffer"), aligned(32)))
int volatile dma_buf_3[1*24]; // 32 KB (32-bit samples)
ADC<1,24> adc3(hadc3, dma_buf_3);

void adc3DmaIsr(void){
    adc3.dmaIsr();
}

PWM pwm(htim1);

void tim1UpdateIsr(void){
    static int cnt=0;
    if (__HAL_TIM_GET_FLAG(&htim1, TIM_FLAG_UPDATE)){
        cnt++;
        if (cnt>20000){
            cnt=0;
            led1.toggle();
        }
    }
    __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE);
}

Vector<float,2000> Time;
Matrix<float,2000,3> X;
Matrix<float,2000,3> Z;

volatile float Z1,Z2,Z3,X1,X2,X3;

void init(void){

    led1.init();
    opamp1.init();
    opamp2.init();
    encoder.init(4096);
    adc1.init();
    adc2.init();
    adc3.init();

    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_2);
    HAL_TIM_Base_Start(&htim3);
    HAL_TIM_Base_Start(&htim4);

    HAL_TIM_Base_Start_IT(&htim1);

    pwm.channelEnable(15);
    pwm.masterEnable(1);
    Vector3i ccr;
    ccr << 6000,6000,6000;
    pwm.set(ccr);

}

volatile float amp,frq;

volatile int ccr1,ccr2,ccr3;
volatile float vs,vc;

void FOCLoop(void){
    static SineGen sine(0.0f, 0.0f, 0.0f, 50e-6f);

}

void maincpp(void)
{
    init();

    while(1){

    }
}

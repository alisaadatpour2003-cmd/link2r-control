/*
 * peripheral.h
 *
 *  Created on: Oct 27, 2025
 *      Author: Aryan
 */
#pragma once
#ifndef PERIPHERAL_H_
#define PERIPHERAL_H_


struct LED{
    GPIO_TypeDef* GPIOx;
    uint16_t GPIO_Pin;
    inline LED(GPIO_TypeDef* GPIOx_, uint16_t GPIO_Pin_)
        : GPIOx(GPIOx_), GPIO_Pin(GPIO_Pin_) {}

    inline void init(){
        set(0);
    }

    inline void toggle(void){
        HAL_GPIO_TogglePin(GPIOx, GPIO_Pin);
    }
    inline void set(int state){
        HAL_GPIO_WritePin(GPIOx, GPIO_Pin, (GPIO_PinState)state);
    }
};

struct Opamp {
    OPAMP_HandleTypeDef& hopamp;
    inline Opamp(OPAMP_HandleTypeDef& hopamp_) : hopamp(hopamp_) {}
    inline void init(){
        HAL_OPAMP_Start(&hopamp);
    }
};

struct Encoder {
    TIM_HandleTypeDef& htim;
    int pulse=4096;
    float gain=_2pi/4096;
    float offset=0.0f;
    float angle=0.0f;

    inline Encoder(TIM_HandleTypeDef& htim_) : htim(htim_){}
    inline void init(int pulse_=4096){
        HAL_TIM_Encoder_Start(&htim, TIM_CHANNEL_1);
        HAL_TIM_Encoder_Start(&htim, TIM_CHANNEL_2);
        HAL_TIM_IC_Start(&htim, TIM_CHANNEL_3);
        htim.Instance->ARR=pulse-1;
        gain = _2pi/(float)(pulse);
    }

    inline float read(void){
        angle = wrap2pifst((float)(((int)(htim.Instance->CNT))
                -((int)(htim.Instance->CCR3)))*gain+offset);
        return angle;
    }
};

template<size_t NumChannels , size_t NumGroups>
struct ADC {
    ADC_HandleTypeDef& hadc;
    volatile int *buffer;
    int data[NumChannels];
    inline ADC(ADC_HandleTypeDef& hadc_,volatile int *buffer_) : hadc(hadc_), buffer(buffer_){}
    inline void init(){
        HAL_ADC_Start_DMA(&hadc, (uint32_t*)buffer, NumChannels*NumGroups);
    }

    // ---- compile-time recursion for channel accumulation ----
    template<size_t I>
    inline void accumulate_channel() {
        if constexpr (I < NumChannels) {
            int acc = 0;
            accumulate_group<I, 0>(acc);
            data[I] = acc;
            accumulate_channel<I + 1>();
        }
    }

    template<size_t I, size_t J>
    inline void accumulate_group(int& acc) {
        if constexpr (J < NumGroups) {
            acc += buffer[J * NumChannels + I];
            accumulate_group<I, J + 1>(acc);
        }
    }

    inline void read() {
        accumulate_channel<0>();
    }

    inline void dmaIsr(){
        DMA_HandleTypeDef* hdma = hadc.DMA_Handle;
        bool tcf=__HAL_DMA_GET_FLAG(hdma, __HAL_DMA_GET_TC_FLAG_INDEX(hdma));
        __HAL_DMA_CLEAR_FLAG(hdma,
            __HAL_DMA_GET_TC_FLAG_INDEX(hdma)  |
            __HAL_DMA_GET_HT_FLAG_INDEX(hdma)  |
            __HAL_DMA_GET_TE_FLAG_INDEX(hdma)  |
            __HAL_DMA_GET_DME_FLAG_INDEX(hdma) |
            __HAL_DMA_GET_FE_FLAG_INDEX(hdma));
        if (tcf){
            read();
        }
    }
};

struct PWM {
    TIM_HandleTypeDef& htim;
    inline PWM(TIM_HandleTypeDef& htim_) : htim(htim_){}
    void channelEnable(uint8_t mask)
    {
        if (mask & 0x1) {
            TIM_CCxChannelCmd(htim.Instance, TIM_CHANNEL_1, TIM_CCx_ENABLE);
        } else {
            TIM_CCxChannelCmd(htim.Instance, TIM_CHANNEL_1, TIM_CCx_DISABLE);
        }
        if (mask & 0x2) {
            TIM_CCxChannelCmd(htim.Instance, TIM_CHANNEL_2, TIM_CCx_ENABLE);
        } else {
            TIM_CCxChannelCmd(htim.Instance, TIM_CHANNEL_2, TIM_CCx_DISABLE);
        }
        if (mask & 0x4) {
            TIM_CCxChannelCmd(htim.Instance, TIM_CHANNEL_3, TIM_CCx_ENABLE);
        } else {
            TIM_CCxChannelCmd(htim.Instance, TIM_CHANNEL_3, TIM_CCx_DISABLE);
        }
        if (mask & 0x8) {
            TIM_CCxChannelCmd(htim.Instance, TIM_CHANNEL_4, TIM_CCx_ENABLE);
        } else {
            TIM_CCxChannelCmd(htim.Instance, TIM_CHANNEL_4, TIM_CCx_DISABLE);
        }
    }
    void masterEnable(bool enable)
    {
        if (enable){
            __HAL_TIM_MOE_ENABLE(&htim);
        }else{
            __HAL_TIM_MOE_DISABLE(&htim);
        }
    }
    void set(const Eigen::Vector3i &ccr){
        htim.Instance->CCR1=ccr(0);
        htim.Instance->CCR2=ccr(1);
        htim.Instance->CCR3=ccr(2);
        htim.Instance->CCR4=(htim.Instance->ARR)>>1;
    }
};


#endif /* PERIPHERAL_H_ */

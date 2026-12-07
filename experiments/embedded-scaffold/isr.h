/*
 * isr.hpp
 *
 *  Created on: Oct 26, 2025
 *      Author: Aryan
 */
#pragma once
#ifndef ISR_H_
#define ISR_H_



#ifdef __cplusplus
extern "C" {
#endif


void maincpp(void);
void adc1DmaIsr(void);
void adc2DmaIsr(void);
void adc3DmaIsr(void);
void tim1UpdateIsr(void);



#ifdef __cplusplus
}
#endif
#endif /* ISR_H_ */

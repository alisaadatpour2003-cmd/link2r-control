/*
 * APPL_MCU.h
 *
 *  Created on: Jun 5, 2024
 *      Author: Aryan
 */

#ifndef INC_APPL_H_
#define INC_APPL_H_

#include "windows.h"
#include "stdio.h"
#include "stdint.h"
#include "iostream"

 // Define a macro to identify the target platform
//#if defined(_WIN32) || defined(_WIN64)
//#define TARGET_PC
//#if defined(_WINDOWS_)
//#define WIN_API
//#elif defined(QT_VERSION)
//#define QT_API
//#elif defined(_MANAGED)
//#define DOTNET_API
//#endif
//#include "stdint.h"
//#elif defined(__STM32F0xx_HAL_H) || defined(__STM32F1xx_HAL_H) || defined(__STM32F2xx_HAL_H) || \
//      defined(__STM32F3xx_HAL_H) || defined(__STM32F4xx_HAL_H) || defined(__STM32F7xx_HAL_H) || \
//      defined(__STM32L0xx_HAL_H) || defined(__STM32L1xx_HAL_H) || defined(__STM32L4xx_HAL_H) || \
//      defined(STM32G0xx_HAL_H) || defined(STM32G4xx_HAL_H) || defined(STM32H7xx_HAL_H) || \
//      defined(STM32WBxx_HAL_H) || defined(STM32WLxx_HAL_H)
//#define TARGET_MCU
//#else
//#error "Unsupported target platform"
//#endif
//
//#ifdef TARGET_MCU
//    // Attribute for functions to be executed from RAM in STM32
//#define RAM_FUNC __attribute__((section(".RamFunc")))
//#else
//    // No special attribute needed for PC
//#define RAM_FUNC
//#endif

#define TARGET_PC

#define RAM_FUNC

#define APPL_RX_BUFFER_SIZE 4096
#define APPL_TX_BUFFER_SIZE 4096
#define APPL_CRC_ERROR 0xFF
#define APPL_FLAG_ERROR 0xFE
#define APPL_OK 0
#define APPL_BUFFER_FULL 1
#define APPL_PACKET_SIZE 9
#define APPL_DATA_SIZE 6
#define APPL_ADDRESS_SIZE 128

RAM_FUNC uint8_t CRC8(uint8_t* data, uint8_t crc, uint8_t len);
RAM_FUNC void APPL_PACK(uint8_t address, uint8_t* DATA, uint8_t* PACK_OUT);
RAM_FUNC uint8_t APPL_UNPACK(uint8_t* PACK_IN, uint8_t* PACK_OUT);
RAM_FUNC void APPL_SCAN(void);
RAM_FUNC uint8_t APPL_MEM_CPY(uint8_t* INPUT_BUFFER, uint32_t RCEIVED_BYTES);
RAM_FUNC uint8_t s(uint8_t address, uint8_t* DATA);
RAM_FUNC void APPL_RECEIVE_CALLBACK(uint8_t rx_address, uint8_t rx_data[6]);
RAM_FUNC int32_t APPL_TRANSMIT(HANDLE hCom);
RAM_FUNC uint8_t APPL_ADD_PACKET(uint8_t address, uint8_t* DATA);
HANDLE SERIAL_INIT(int COM_NUM);
int SERIAL_RECEIVE(HANDLE hCom);

#endif /* INC_APPL_H_ */

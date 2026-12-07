#include <iostream>
#include <windows.h>
#include <stdio.h>
#include "stdint.h"
#include "appl.h"

HANDLE hCom;

#define AX12_MAX_PARAM_LEN 2  // max 2 data bytes as per your requirement


typedef struct {
    uint8_t id;
    uint8_t instruction;
    uint8_t address;
    uint8_t param_len;                 // number of data bytes only (excluding address)
    uint8_t params[AX12_MAX_PARAM_LEN];
} AX12_SendPacket_t;



typedef struct {
    uint8_t id;
    uint8_t error;
    uint8_t instruction;
    uint8_t param_len;
    uint8_t address;
    uint8_t params[AX12_MAX_PARAM_LEN];
} AX12_ReceivePacket_t;




RAM_FUNC void APPL_RECEIVE_CALLBACK(uint8_t rx_address, uint8_t rx_data[6])
{
    if (rx_address < APPL_ADDRESS_SIZE)
    {//Data Received
        AX12_ReceivePacket_t AX12_rx;
        AX12_rx.id = ((rx_address) & 3);
        AX12_rx.instruction = ((rx_address >> 2) & 15);
        AX12_rx.error = rx_data[0];
        AX12_rx.param_len = ((rx_address >> 5) & 3);
        AX12_rx.params[0] = rx_data[1];
        AX12_rx.params[1] = rx_data[2];
        AX12_rx.address = rx_data[3];

        std::cout << "Response ID:" << (int)AX12_rx.id << std::endl;
        std::cout << "Response error:" << (int)AX12_rx.error << std::endl;
        std::cout << "Response param_len:" << (int)AX12_rx.param_len << std::endl;
        std::cout << "Response params[0]:" << (int)AX12_rx.params[0] << std::endl;
        std::cout << "Response params[1]:" << (int)AX12_rx.params[1] << std::endl;


    }
    else {//Packet Error

    }
}
  void APPL_Translate(AX12_SendPacket_t AX12_tx) {
    uint8_t APPL_DATA[6] = { 0 };
    uint8_t APPL_ADDRESS = 0;
    APPL_ADDRESS |= AX12_tx.id & 3;
    APPL_ADDRESS |= (AX12_tx.instruction & 15) << 2;
    APPL_ADDRESS |= (AX12_tx.param_len & 3) << 5;
    APPL_DATA[0] = AX12_tx.address; //address
    APPL_DATA[1] = AX12_tx.params[0]; //Data 1
    APPL_DATA[2] = AX12_tx.params[1]; //Data 2
    APPL_DATA[3] = 0; //Data 3
    APPL_DATA[4] = 0; //Data 4
    APPL_DATA[5] = 0; //null
    APPL_ADD_PACKET(APPL_ADDRESS, APPL_DATA);
}

void ping(uint8_t motor_id){
    AX12_SendPacket_t AX12_tx;
    AX12_tx.id = motor_id;
    AX12_tx.instruction = 0x01;
    AX12_tx.address = 0;
    AX12_tx.param_len = 0;
    AX12_tx.params[0] = 0;
    AX12_tx.params[1] = 0;
    APPL_Translate(AX12_tx);
    APPL_TRANSMIT(hCom);
    Sleep(100);
    SERIAL_RECEIVE(hCom);
}


void present_positon(uint8_t motor_id) {
    AX12_SendPacket_t AX12_tx;
    AX12_tx.id = motor_id;
    AX12_tx.instruction = 0x02;
    AX12_tx.address = 0x24;
    AX12_tx.param_len = 0x01;
    AX12_tx.params[0] = 2;
    AX12_tx.params[1] = 0;
    APPL_Translate(AX12_tx);
    APPL_TRANSMIT(hCom);
    Sleep(100);
    SERIAL_RECEIVE(hCom);
}

void Goal_positon(uint8_t motor_id, uint16_t Goal_position) {
    AX12_SendPacket_t AX12_tx;
    AX12_tx.id = motor_id;
    AX12_tx.instruction = 0x03;
    AX12_tx.address = 0x1E;
    AX12_tx.param_len = 0x02;
    AX12_tx.params[0] = Goal_position & 0xFF;
    AX12_tx.params[1] = (Goal_position >> 8) & 0xFF;
    APPL_Translate(AX12_tx);
    APPL_TRANSMIT(hCom);
    Sleep(100);
    SERIAL_RECEIVE(hCom);
}




void present_speed(uint8_t motor_id) {
    AX12_SendPacket_t AX12_tx;
    AX12_tx.id = motor_id;
    AX12_tx.instruction = 0x02;
    AX12_tx.address = 0x26;
    AX12_tx.param_len = 0x02;
    AX12_tx.params[0] = 0;
    AX12_tx.params[1] = 0;
    APPL_Translate(AX12_tx);
    APPL_TRANSMIT(hCom);
    Sleep(100);
    SERIAL_RECEIVE(hCom);
}

void Goal_speed(uint8_t motor_id, uint16_t Goal_Speed) {
    AX12_SendPacket_t AX12_tx;
    AX12_tx.id = motor_id;
    AX12_tx.instruction = 0x03;
    AX12_tx.address = 0x20;
    AX12_tx.param_len = 0x02;
    AX12_tx.params[0] = Goal_Speed & 0xFF;
    AX12_tx.params[1] = (Goal_Speed >> 8) & 0xFF;
    APPL_Translate(AX12_tx);
    APPL_TRANSMIT(hCom);
    Sleep(100);
    SERIAL_RECEIVE(hCom);
}


void Torque_Enable(uint8_t motor_id, uint8_t status) {
    AX12_SendPacket_t AX12_tx;
    AX12_tx.id = motor_id;
    AX12_tx.instruction = 0x03;
    AX12_tx.address = 0x18;
    AX12_tx.param_len = 0x01;
    AX12_tx.params[0] =0x01;
    AX12_tx.params[1] = 0;
    APPL_Translate(AX12_tx);
    APPL_TRANSMIT(hCom);
    Sleep(100);
    SERIAL_RECEIVE(hCom);
}

void Torque_Limit(uint8_t motor_id , uint8_t Torque_Limit) {
    AX12_SendPacket_t AX12_tx;
    AX12_tx.id = motor_id;
    AX12_tx.instruction = 0x03;
    AX12_tx.address = 0x22;
    AX12_tx.param_len = 0x02;
    AX12_tx.params[0] = Torque_Limit & 0xFF;
    AX12_tx.params[1] = (Torque_Limit >> 8) & 0xFF;
    APPL_Translate(AX12_tx);
    APPL_TRANSMIT(hCom);
    Sleep(100);
    SERIAL_RECEIVE(hCom);
}


void present_Load(uint8_t motor_id) {
    AX12_SendPacket_t AX12_tx;
    AX12_tx.id = motor_id;
    AX12_tx.instruction = 0x02;
    AX12_tx.address = 0x28;
    AX12_tx.param_len = 0x02;
    AX12_tx.params[0] = 0;
    AX12_tx.params[1] = 0;
    APPL_Translate(AX12_tx);
    APPL_TRANSMIT(hCom);
    Sleep(100);
    SERIAL_RECEIVE(hCom);
}

    int main()
    {
        hCom = SERIAL_INIT(3);

    while(1) {
       //Torque_Enable(1,1);
        Torque_Limit(1,1023);
        Goal_speed(1, 0);
        Goal_positon(1, 900);
        //ping(1);
        //Sleep(100);        //present_positon(1);
        //present_Load(1);
        }
    }

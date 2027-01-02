#pragma once

// bump this when changing the CAN packet
#define CAN_PACKET_VERSION 4

#if !defined(STM32F4)
  #define CANFD
  #define CANPACKET_DATA_SIZE_MAX 64U
#else
  #define CANPACKET_DATA_SIZE_MAX 8U
#endif

// CANPacket_t, CANPACKET_HEAD_SIZE, dlc_to_len and GET_LEN come from opendbc (sized by CANPACKET_DATA_SIZE_MAX above)
#include "opendbc/safety/can.h"

#define GET_BUS(msg) ((msg)->bus)
#define GET_ADDR(msg) ((msg)->addr)

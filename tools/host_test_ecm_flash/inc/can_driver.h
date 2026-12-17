#pragma once
#include "Arduino.h"
struct CanDriver { static bool transmit(uint32_t id,bool,bool,uint8_t dlc,const uint8_t*d); };

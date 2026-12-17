#pragma once
#include "../Arduino.h"
struct twai_message_t { uint32_t identifier; uint8_t data_length_code; uint8_t extd; uint8_t rtr; uint8_t data[8]; };

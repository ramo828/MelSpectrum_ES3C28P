// ============================================================================
//  ft6336.h  -  FT6336G kapasitiv toxunma sürücüsü (I2C, sorğu rejimi)
// ============================================================================
#pragma once
#include <Arduino.h>
#include <Wire.h>

bool ftBegin(TwoWire& wire);                       // sıfırla və cihazı yoxla
bool ftRead(uint16_t& rawX, uint16_t& rawY);       // toxunma varsa true (xam koordinatlar)

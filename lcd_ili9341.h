// ============================================================================
//  lcd_ili9341.h  -  ILI9341V (SPI) ekran sürücüsü, ESP-IDF spi_master + DMA
// ============================================================================
#pragma once
#include <Arduino.h>

void lcdBegin();                                                  // SPI + ekranı başlat, qara ekran, işıq aç
void lcdSetBacklight(bool on);
void lcdFillRect(int x, int y, int w, int h, uint16_t rgb565);    // sadə düz rəngli düzbucaqlı
// px: RGB565 piksellər, hər piksel BIG-ENDIAN (yuxarı bayt əvvəl). Bayt sayı = w*h*2
void lcdPushArea(int x0, int y0, int x1, int y1, const uint8_t* px);
void lcdColorTest();                                              // sol->sağ: QIRMIZI, YAŞIL, MAVİ

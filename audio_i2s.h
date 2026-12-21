// ============================================================================
//  audio_i2s.h  -  I2S mikrofon girişi + ES8311 + arxa plan analiz tapşırığı
// ============================================================================
#pragma once
#include <Arduino.h>
#include <Wire.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "mel_dsp.h"

struct AudioStatus {
  bool     codecFound;     // ES8311 I2C-də cavab verdi
  bool     codecIdOk;      // çip ID 0x83 0x11
  uint8_t  codecAddr;
  bool     micAlive;       // mikrofon datasında siqnal aşkarlandı
  int      dinPin;         // seçilmiş I2S data giriş pini
  int      channel;        // 0 = sol, 1 = sağ
  float    stdL, stdR;     // probda ölçülən nümunə standart kənarlaşması
};

extern QueueHandle_t g_melQueue;     // MelFrame göndərilir
extern MelAnalyzer   g_mel;          // filtr bankı (etiketlər üçün də lazımdır)
extern AudioStatus   g_audio;

bool audioBegin(TwoWire& wire);      // I2S + kodek + avtomatik pin/kanal seçimi
void audioStartTask();               // analiz tapşırığını (core 0) işə sal

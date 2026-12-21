// ============================================================================
//  es8311.h  -  ES8311 audio kodek sürücüsü (yalnız mikrofon / ADC yolu)
//  Başlatma ardıcıllığı Espressif-in açıq istinad sürücüsünə (esp_codec_dev /
//  ESP-ADF es8311) əsaslanır: slave rejim, MCLK = 256 x Fs, I2S 16-bit.
// ============================================================================
#pragma once
#include <Arduino.h>
#include <Wire.h>

class ES8311 {
 public:
  // I2C-də kodeki tapır (addr=0 olsa 0x18 və 0x19 yoxlanır). Çip ID-ni (0x83 0x11) oxuyur.
  bool begin(TwoWire& wire, uint8_t addr = 0);

  // ADC (mikrofon) yolunu işə salır. MCLK artıq verilməlidir (256 x sampleRate).
  bool startMic(uint32_t sampleRate, uint8_t micGain /*0..7 -> 0..42 dB*/);

  void setMicGain(uint8_t gain);        // 0..7  (hər addım 6 dB)
  void setAdcVolume(uint8_t vol);       // 0..255 (0xBF = 0 dB)

  uint8_t address() const { return addr_; }
  uint8_t chipId1() const { return id1_; }
  uint8_t chipId2() const { return id2_; }

  bool writeReg(uint8_t reg, uint8_t val);
  int  readReg(uint8_t reg);            // -1 = xəta

 private:
  TwoWire* w_ = nullptr;
  uint8_t addr_ = 0;
  uint8_t id1_ = 0, id2_ = 0;
};

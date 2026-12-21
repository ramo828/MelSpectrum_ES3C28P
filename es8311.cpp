// ============================================================================
//  es8311.cpp
// ============================================================================
#include "es8311.h"

// Registr ünvanları (ES8311 datasheet)
#define REG_RESET      0x00
#define REG_CLK1       0x01
#define REG_CLK2       0x02
#define REG_CLK3       0x03
#define REG_CLK4       0x04
#define REG_CLK5       0x05
#define REG_CLK6       0x06
#define REG_CLK7       0x07
#define REG_CLK8       0x08
#define REG_SDPIN      0x09
#define REG_SDPOUT     0x0A
#define REG_SYS0B      0x0B
#define REG_SYS0C      0x0C
#define REG_SYS0D      0x0D
#define REG_SYS0E      0x0E
#define REG_SYS10      0x10
#define REG_SYS11      0x11
#define REG_SYS12      0x12
#define REG_SYS13      0x13
#define REG_SYS14      0x14
#define REG_ADC15      0x15
#define REG_ADC16      0x16
#define REG_ADC17      0x17
#define REG_ADC1C      0x1C
#define REG_DAC37      0x37
#define REG_GP45       0x45
#define REG_CHIP_ID1   0xFD
#define REG_CHIP_ID2   0xFE

bool ES8311::writeReg(uint8_t reg, uint8_t val) {
  w_->beginTransmission(addr_);
  w_->write(reg);
  w_->write(val);
  return w_->endTransmission() == 0;
}

int ES8311::readReg(uint8_t reg) {
  w_->beginTransmission(addr_);
  w_->write(reg);
  if (w_->endTransmission(true) != 0) return -1;
  if (w_->requestFrom((int)addr_, 1) != 1) return -1;
  return w_->read();
}

bool ES8311::begin(TwoWire& wire, uint8_t addr) {
  w_ = &wire;
  const uint8_t cand[2] = {0x18, 0x19};
  for (int i = 0; i < 2; i++) {
    const uint8_t a = addr ? addr : cand[i];
    addr_ = a;
    const int id1 = readReg(REG_CHIP_ID1);
    if (id1 >= 0) {
      id1_ = (uint8_t)id1;
      const int id2 = readReg(REG_CHIP_ID2);
      id2_ = id2 >= 0 ? (uint8_t)id2 : 0;
      return true;               // cavab verən cihaz tapıldı (ID-ni çağıran yoxlaya bilər)
    }
    if (addr) break;
  }
  addr_ = 0;
  return false;
}

bool ES8311::startMic(uint32_t sampleRate, uint8_t micGain) {
  (void)sampleRate;  // MCLK = 256 x Fs olduğundan bölücü qiymətləri bütün Fs üçün eynidir
  if (!addr_) return false;
  bool ok = true;

  // --- Sıfırlama və ilkin vəziyyət (Espressif es8311_init ardıcıllığı) ---
  ok &= writeReg(REG_RESET, 0x1F);
  delay(20);
  ok &= writeReg(REG_RESET, 0x00);
  ok &= writeReg(REG_RESET, 0x00);
  ok &= writeReg(REG_CLK1, 0x30);
  ok &= writeReg(REG_CLK2, 0x00);
  ok &= writeReg(REG_CLK3, 0x10);
  ok &= writeReg(REG_ADC16, 0x24);
  ok &= writeReg(REG_CLK4, 0x10);
  ok &= writeReg(REG_CLK5, 0x00);
  ok &= writeReg(REG_SYS0B, 0x00);
  ok &= writeReg(REG_SYS0C, 0x00);
  ok &= writeReg(REG_SYS10, 0x1F);
  ok &= writeReg(REG_SYS11, 0x7F);
  ok &= writeReg(REG_RESET, 0x80);     // güc açıq, SLAVE rejim (BCLK/LRCK ESP32-dən gəlir)

  // --- Saat ağacı: MCLK pin-dən, MCLK = 256 x Fs ---
  ok &= writeReg(REG_CLK1, 0x3F);      // bütün saatlar açıq, MCLK mənbəyi = MCLK pini
  ok &= writeReg(REG_CLK2, 0x00);      // pre_div = 1, pre_multi = x1
  ok &= writeReg(REG_CLK3, 0x10);      // ADC OSR
  ok &= writeReg(REG_CLK4, 0x10);      // DAC OSR
  ok &= writeReg(REG_CLK5, 0x00);      // adc_div = dac_div = 1
  ok &= writeReg(REG_CLK6, 0x03);      // BCLK bölücü (slave rejimdə əhəmiyyətsiz)
  ok &= writeReg(REG_CLK7, 0x00);      // LRCK bölücü (yüksək bayt)
  ok &= writeReg(REG_CLK8, 0xFF);      // LRCK = MCLK/256

  // --- Rəqəmsal interfeys: I2S, 16-bit, mute söndürülü ---
  ok &= writeReg(REG_SDPIN, 0x0C);
  ok &= writeReg(REG_SDPOUT, 0x0C);

  // --- Analoq hissə və ADC ---
  ok &= writeReg(REG_SYS0D, 0x01);     // analoq sxemin gücü
  ok &= writeReg(REG_SYS0E, 0x02);     // PGA + ADC modulyator aktiv
  ok &= writeReg(REG_SYS12, 0x00);     // DAC gücü açıq (səssiz qalacaq)
  ok &= writeReg(REG_SYS13, 0x10);
  ok &= writeReg(REG_ADC1C, 0x6A);     // ADC ekvalayzer bypass, DC ofset təmizlənir
  ok &= writeReg(REG_DAC37, 0x08);     // DAC ekvalayzer bypass
  ok &= writeReg(REG_SYS14, 0x1A);     // analoq mikrofon (MIC1P/N), PGA
  ok &= writeReg(REG_ADC15, 0x40);
  ok &= writeReg(REG_GP45, 0x00);
  setMicGain(micGain);
  setAdcVolume(0xBF);                  // 0 dB
  return ok;
}

void ES8311::setMicGain(uint8_t gain) {
  if (gain > 7) gain = 7;
  writeReg(REG_ADC16, gain);
}

void ES8311::setAdcVolume(uint8_t vol) { writeReg(REG_ADC17, vol); }

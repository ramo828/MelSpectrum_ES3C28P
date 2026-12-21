// ============================================================================
//  mel_dsp.h  -  FFT + mel filtr bankı (Arduino-dan asılı deyil, PC-də test olunur)
// ============================================================================
#pragma once
#include <stdint.h>
#include "app_config.h"

#define FFT_BINS (FFT_SIZE / 2 + 1)

// Bir analiz kadrının nəticəsi
struct MelFrame {
  float db[MEL_BANDS];  // hər mel zolağının gücü, dBFS (tilt daxil)
  float rmsDb;          // kadrın RMS səviyyəsi, dBFS
  float peakHz;         // ən güclü FFT tezliyi (Hz)
  float peakDb;         // həmin tezlikdəki güc (dBFS)
};

class MelAnalyzer {
 public:
  // Pəncərə, FFT cədvəlləri və mel filtr bankını hazırlayır
  void begin();

  // samples: FFT_SIZE ədəd int16 nümunə. out: nəticə
  void process(const int16_t* samples, MelFrame& out);

  // Zolağın mərkəz tezliyi (Hz)
  float bandCenterHz(int b) const { return centerHz_[b]; }

  // Hz -> kəsr zolaq indeksi (tam ədəd = həmin zolağın mərkəzi). Aralıqdan kənarda mənfi/böyük dəyər
  float bandPosOfHz(float hz) const;

 private:
  void fft();

  float win_[FFT_SIZE];
  float cos_[FFT_SIZE / 2];
  float sin_[FFT_SIZE / 2];
  uint16_t rev_[FFT_SIZE];
  float re_[FFT_SIZE];
  float im_[FFT_SIZE];
  float pw_[FFT_BINS];

  // Seyrək mel filtr bankı
  static const int WEIGHT_CAP = 2 * FFT_BINS + 2 * MEL_BANDS + 16;
  int bandStart_[MEL_BANDS];
  int bandLen_[MEL_BANDS];
  int bandOff_[MEL_BANDS];
  float weights_[WEIGHT_CAP];
  float centerHz_[MEL_BANDS];
  float tilt_[MEL_BANDS];

  float melLo_ = 0, melStep_ = 1;
  float pwNorm_ = 1;
};

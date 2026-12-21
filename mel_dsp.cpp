// ============================================================================
//  mel_dsp.cpp
//  Addımlar: DC çıxarma -> Hann pəncərəsi -> FFT -> güc spektri -> mel filtrləri -> dB
//  Normallaşdırma: tam şkala (±1.0) sinus siqnalı pik FFT binində 0 dB verir.
// ============================================================================
#include "mel_dsp.h"
#include <math.h>
#include <string.h>

static inline float hz2mel(float f) { return 2595.0f * log10f(1.0f + f / 700.0f); }
static inline float mel2hz(float m) { return 700.0f * (powf(10.0f, m / 2595.0f) - 1.0f); }

void MelAnalyzer::begin() {
  const float TWO_PI_F = 6.28318530717958647692f;

  // --- Hann pəncərəsi (periodik) ---
  double sumW = 0;
  for (int i = 0; i < FFT_SIZE; i++) {
    win_[i] = 0.5f - 0.5f * cosf(TWO_PI_F * i / FFT_SIZE);
    sumW += win_[i];
  }
  // Tam şkala sinus (A=1): |X[k]| = A * sumW / 2  ->  güc = (sumW/2)^2
  pwNorm_ = (float)(1.0 / ((sumW * 0.5) * (sumW * 0.5)));

  // --- FFT cədvəlləri ---
  for (int k = 0; k < FFT_SIZE / 2; k++) {
    cos_[k] = cosf(TWO_PI_F * k / FFT_SIZE);
    sin_[k] = sinf(TWO_PI_F * k / FFT_SIZE);
  }
  int bits = 0;
  while ((1 << bits) < FFT_SIZE) bits++;
  for (int i = 0; i < FFT_SIZE; i++) {
    int r = 0;
    for (int b = 0; b < bits; b++)
      if (i & (1 << b)) r |= 1 << (bits - 1 - b);
    rev_[i] = (uint16_t)r;
  }

  // --- Mel filtr bankı ---
  float fmax = MEL_FMAX_HZ;
  if (fmax > SAMPLE_RATE / 2.0f) fmax = SAMPLE_RATE / 2.0f;
  melLo_ = hz2mel(MEL_FMIN_HZ);
  const float melHi = hz2mel(fmax);
  melStep_ = (melHi - melLo_) / (MEL_BANDS + 1);
  const float binHz = (float)SAMPLE_RATE / FFT_SIZE;

  int off = 0;
  for (int b = 0; b < MEL_BANDS; b++) {
    const float fl = mel2hz(melLo_ + b * melStep_);
    const float fc = mel2hz(melLo_ + (b + 1) * melStep_);
    const float fr = mel2hz(melLo_ + (b + 2) * melStep_);
    centerHz_[b] = fc;
    tilt_[b] = (MEL_TILT_DB_OCT) * log2f(fc / 1000.0f);

    int k0 = (int)ceilf(fl / binHz);
    int k1 = (int)floorf(fr / binHz);
    if (k0 < 1) k0 = 1;
    if (k1 > FFT_SIZE / 2) k1 = FFT_SIZE / 2;

    bandOff_[b] = off;
    int start = k0, len = 0;
    float sum = 0;
    for (int k = k0; k <= k1 && off + len < WEIGHT_CAP; k++) {
      const float f = k * binHz;
      float w = (f <= fc) ? (f - fl) / (fc - fl) : (fr - f) / (fr - fc);
      if (w < 0) w = 0;
      weights_[off + len] = w;
      sum += w;
      len++;
    }
    if (len == 0 || sum <= 0) {
      // Üçbucaq heç bir bin tutmursa, ən yaxın bini götür
      int k = (int)lroundf(fc / binHz);
      if (k < 1) k = 1;
      if (k > FFT_SIZE / 2) k = FFT_SIZE / 2;
      start = k;
      len = 1;
      weights_[off] = 1.0f;
      sum = 1.0f;
    }
#if MEL_NORM_AREA
    for (int i = 0; i < len; i++) weights_[off + i] /= sum;
#endif
    bandStart_[b] = start;
    bandLen_[b] = len;
    off += len;
  }
}

float MelAnalyzer::bandPosOfHz(float hz) const {
  if (hz <= 0) return -1000.0f;
  return (hz2mel(hz) - melLo_) / melStep_ - 1.0f;
}

void MelAnalyzer::fft() {
  // Bit-tərsinə sıralama artıq giriş yazılarkən edilib. Radix-2 DIT.
  for (int len = 2; len <= FFT_SIZE; len <<= 1) {
    const int half = len >> 1;
    const int step = FFT_SIZE / len;
    for (int i = 0; i < FFT_SIZE; i += len) {
      for (int j = 0; j < half; j++) {
        const float wr = cos_[j * step];
        const float wi = -sin_[j * step];
        const int a = i + j, b = a + half;
        const float tr = re_[b] * wr - im_[b] * wi;
        const float ti = re_[b] * wi + im_[b] * wr;
        re_[b] = re_[a] - tr;
        im_[b] = im_[a] - ti;
        re_[a] += tr;
        im_[a] += ti;
      }
    }
  }
}

void MelAnalyzer::process(const int16_t* x, MelFrame& out) {
  // 1) DC komponentini çıxar
  float mean = 0;
  for (int i = 0; i < FFT_SIZE; i++) mean += x[i];
  mean /= FFT_SIZE;

  // 2) Pəncərələ, [-1,1] aralığına gətir, bit-tərsinə yerə yaz; RMS hesabla
  const float inv = 1.0f / 32768.0f;
  double e = 0;
  for (int i = 0; i < FFT_SIZE; i++) {
    const float s = (x[i] - mean) * inv;
    e += (double)s * s;
    re_[rev_[i]] = s * win_[i];
    im_[rev_[i]] = 0.0f;
  }
  out.rmsDb = 20.0f * log10f(sqrtf((float)(e / FFT_SIZE)) + 1e-9f);

  // 3) FFT və güc spektri
  fft();
  for (int k = 0; k < FFT_BINS; k++) pw_[k] = (re_[k] * re_[k] + im_[k] * im_[k]) * pwNorm_;

  // 4) Pik tezlik (parabolik interpolyasiya ilə)
  int kp = 2;
  float pm = pw_[2];
  for (int k = 3; k < FFT_BINS - 1; k++)
    if (pw_[k] > pm) { pm = pw_[k]; kp = k; }
  float delta = 0;
  {
    const float a = logf(pw_[kp - 1] + 1e-20f), b = logf(pw_[kp] + 1e-20f), c = logf(pw_[kp + 1] + 1e-20f);
    const float den = a - 2 * b + c;
    if (fabsf(den) > 1e-9f) delta = 0.5f * (a - c) / den;
    if (delta > 0.5f) delta = 0.5f;
    if (delta < -0.5f) delta = -0.5f;
  }
  out.peakHz = (kp + delta) * (float)SAMPLE_RATE / FFT_SIZE;
  out.peakDb = 10.0f * log10f(pm + 1e-12f);

  // 5) Mel zolaqları -> dB
  for (int b = 0; b < MEL_BANDS; b++) {
    const float* w = &weights_[bandOff_[b]];
    const float* p = &pw_[bandStart_[b]];
    float acc = 0;
    for (int i = 0; i < bandLen_[b]; i++) acc += w[i] * p[i];
    out.db[b] = 10.0f * log10f(acc + 1e-12f) + tilt_[b];
  }
}

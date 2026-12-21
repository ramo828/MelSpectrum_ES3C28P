// ============================================================================
//  audio_i2s.cpp
//  I2S (ESP32-S3 master, RX) -> ES8311 ADC (slave). MCLK = 256 x Fs, 16-bit stereo.
// ============================================================================
#include "audio_i2s.h"
#include "app_config.h"
#include "es8311.h"
#include "driver/i2s_std.h"
#include "freertos/task.h"
#include <math.h>
#include <string.h>

QueueHandle_t g_melQueue = nullptr;
MelAnalyzer   g_mel;
AudioStatus   g_audio;

static i2s_chan_handle_t s_rx = nullptr;
static ES8311 s_codec;

// ---------------------------------------------------------------------------
static bool i2sOpen(int dinPin) {
  i2s_chan_config_t cc = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
  cc.dma_desc_num = 6;
  cc.dma_frame_num = 256;
  if (i2s_new_channel(&cc, nullptr, &s_rx) != ESP_OK) return false;

  i2s_std_config_t sc;
  memset(&sc, 0, sizeof(sc));
  sc.clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(SAMPLE_RATE);
  sc.clk_cfg.mclk_multiple = I2S_MCLK_MULTIPLE_256;
  sc.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO);
  sc.gpio_cfg.mclk = (gpio_num_t)PIN_I2S_MCLK;
  sc.gpio_cfg.bclk = (gpio_num_t)PIN_I2S_BCLK;
  sc.gpio_cfg.ws   = (gpio_num_t)PIN_I2S_WS;
  sc.gpio_cfg.dout = I2S_GPIO_UNUSED;              // yalnız qəbul (RX) – dinamik istifadə olunmur
  sc.gpio_cfg.din  = (gpio_num_t)dinPin;
  if (i2s_channel_init_std_mode(s_rx, &sc) != ESP_OK) { i2s_del_channel(s_rx); s_rx = nullptr; return false; }
  if (i2s_channel_enable(s_rx) != ESP_OK)              { i2s_del_channel(s_rx); s_rx = nullptr; return false; }
  return true;
}

static void i2sClose() {
  if (!s_rx) return;
  i2s_channel_disable(s_rx);
  i2s_del_channel(s_rx);
  s_rx = nullptr;
}

// ---------------------------------------------------------------------------
//  Qısa yoxlama: ~0.25 s atılır, ~0.25 s ölçülür. Hər kanal üçün std və "fərq nisbəti"
//  (real səs = yaxın nümunələr əlaqəlidir -> nisbət < 1; təsadüfi/boş pin ~ 1 və ya 0 std)
// ---------------------------------------------------------------------------
struct Probe { float stdL, stdR, rL, rR; };

static Probe probe() {
  static int16_t buf[512 * 2];
  size_t got = 0;
  for (int i = 0; i < 8; i++) i2s_channel_read(s_rx, buf, sizeof(buf), &got, 500);

  double s[2] = {0, 0}, s2[2] = {0, 0}, d2[2] = {0, 0};
  int16_t prev[2] = {0, 0};
  long n = 0;
  for (int blk = 0; blk < 8; blk++) {
    if (i2s_channel_read(s_rx, buf, sizeof(buf), &got, 500) != ESP_OK) continue;
    const int frames = got / 4;
    for (int i = 0; i < frames; i++) {
      for (int c = 0; c < 2; c++) {
        const int16_t v = buf[i * 2 + c];
        s[c] += v;
        s2[c] += (double)v * v;
        const double d = (double)v - prev[c];
        if (n + i > 0) d2[c] += d * d;
        prev[c] = v;
      }
    }
    n += frames;
  }
  Probe p = {0, 0, 1, 1};
  if (n > 16) {
    float sd[2], r[2];
    for (int c = 0; c < 2; c++) {
      const double mean = s[c] / n;
      const double var = s2[c] / n - mean * mean;
      sd[c] = var > 0 ? (float)sqrt(var) : 0.0f;
      r[c] = var > 1e-9 ? (float)(d2[c] / (2.0 * var * n)) : 1.0f;
    }
    p.stdL = sd[0]; p.stdR = sd[1]; p.rL = r[0]; p.rR = r[1];
  }
  return p;
}

static float scoreOf(const Probe& p) {
  const float sd = fmaxf(p.stdL, p.stdR);
  if (sd < 1.5f) return -1.0f;                      // ölü / sabit
  const float r = (p.stdL >= p.stdR) ? p.rL : p.rR;
  return 1.0f - r;                                  // daha əlaqəli = daha yaxşı
}

// ---------------------------------------------------------------------------
bool audioBegin(TwoWire& wire) {
  memset(&g_audio, 0, sizeof(g_audio));
  g_audio.dinPin = MIC_DIN_PIN ? MIC_DIN_PIN : PIN_I2S_DIN_A;

  // 1) I2S başlasın ki, MCLK/BCLK/LRCK kodekə çatsın
  if (!i2sOpen(g_audio.dinPin)) {
    Serial.println("[audio] XƏTA: I2S kanalı açılmadı");
    return false;
  }
  delay(20);

  // 2) Kodek
  g_audio.codecFound = s_codec.begin(wire, ES8311_I2C_ADDR);
  if (!g_audio.codecFound) {
    Serial.println("[audio] XƏTA: ES8311 I2C-də tapılmadı (0x18/0x19)");
    return false;
  }
  g_audio.codecAddr = s_codec.address();
  g_audio.codecIdOk = (s_codec.chipId1() == 0x83 && s_codec.chipId2() == 0x11);
  Serial.printf("[audio] ES8311 tapıldı: I2C 0x%02X, ID=%02X %02X %s\n", g_audio.codecAddr,
                s_codec.chipId1(), s_codec.chipId2(), g_audio.codecIdOk ? "(OK)" : "(gözlənilməz ID!)");
  if (!s_codec.startMic(SAMPLE_RATE, ES8311_MIC_GAIN)) Serial.println("[audio] XƏBƏRDARLIQ: kodek registr yazılarından biri uğursuz oldu");
  delay(100);

  // 3) Data pinini və kanalı seç
  Probe pa = probe();
  Serial.printf("[audio] DIN=IO%d  stdL=%.1f stdR=%.1f  rL=%.2f rR=%.2f\n", g_audio.dinPin, pa.stdL, pa.stdR, pa.rL, pa.rR);
  Probe best = pa;
  if (!MIC_DIN_PIN) {
    const float sa = scoreOf(pa);
    if (sa < 0.05f) {                                // A pini zəif görünür -> B-ni yoxla
      i2sClose();
      if (i2sOpen(PIN_I2S_DIN_B)) {
        delay(50);
        Probe pb = probe();
        Serial.printf("[audio] DIN=IO%d  stdL=%.1f stdR=%.1f  rL=%.2f rR=%.2f\n", PIN_I2S_DIN_B, pb.stdL, pb.stdR, pb.rL, pb.rR);
        if (scoreOf(pb) > sa) { g_audio.dinPin = PIN_I2S_DIN_B; best = pb; }
        else { i2sClose(); i2sOpen(PIN_I2S_DIN_A); g_audio.dinPin = PIN_I2S_DIN_A; }
      } else {
        i2sOpen(PIN_I2S_DIN_A);
      }
    }
  }
  g_audio.stdL = best.stdL;
  g_audio.stdR = best.stdR;
  g_audio.micAlive = fmaxf(best.stdL, best.stdR) >= 1.5f;
#if MIC_CHANNEL == 1
  g_audio.channel = 0;
#elif MIC_CHANNEL == 2
  g_audio.channel = 1;
#else
  g_audio.channel = (best.stdR > best.stdL * 1.5f) ? 1 : 0;
#endif
  Serial.printf("[audio] seçim: DIN=IO%d, kanal=%s, mikrofon %s\n", g_audio.dinPin,
                g_audio.channel ? "SAĞ" : "SOL", g_audio.micAlive ? "aktivdir" : "SİQNAL YOXDUR");
  return true;
}

// ---------------------------------------------------------------------------
static void audioTask(void*) {
  static int16_t stereo[HOP_SIZE * 2];
  static int16_t ring[FFT_SIZE];
  static MelFrame frame;
  memset(ring, 0, sizeof(ring));
  const int ch = g_audio.channel;

  for (;;) {
    size_t got = 0;
    const esp_err_t e = i2s_channel_read(s_rx, stereo, sizeof(stereo), &got, 1000);
    if (e != ESP_OK || got != sizeof(stereo)) continue;

    memmove(ring, ring + HOP_SIZE, (FFT_SIZE - HOP_SIZE) * sizeof(int16_t));
    int16_t* dst = ring + (FFT_SIZE - HOP_SIZE);
    for (int i = 0; i < HOP_SIZE; i++) dst[i] = stereo[i * 2 + ch];

    g_mel.process(ring, frame);
    xQueueSend(g_melQueue, &frame, 0);              // növbə doludursa kadr atılır
  }
}

void audioStartTask() {
  g_melQueue = xQueueCreate(24, sizeof(MelFrame));
  xTaskCreatePinnedToCore(audioTask, "mel_audio", 8192, nullptr, 5, nullptr, 0);
}

// ============================================================================
//  MelSpectrum_ES3C28P.ino
//  ES3C28P (2.8" IPS ESP32-S3, ILI9341V + FT6336G + ES8311) üçün canlı
//  MEL SPEKTRUM analizatoru.  LVGL 9.6.x, Arduino-ESP32 core 3.x
//
//  Ekran (landşaft 320x240):
//    - yuxarı: [-] [+] [Pause] düymələri və pik tezlik / səviyyə məlumatı
//    - orta  : 40 mel zolağı üçün canlı sütun diaqramı (pik işarələri ilə)
//    - aşağı : mel spektroqram (zaman -> sağa, tezlik yuxarı), ~10 saniyə tarixçə
//  "Pause" -> görüntü dayanır, spektroqrama toxunsanız vaxt/tezlik/dB oxunur.
//  BOOT düyməsini 1.5 san basılı saxlasanız toxunma kalibrləməsi təkrarlanır.
// ============================================================================
#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <lvgl.h>
#include "esp_heap_caps.h"
#include "esp_system.h"

#include "app_config.h"
#include "lcd_ili9341.h"
#include "ft6336.h"
#include "audio_i2s.h"
#include "ui_types.h"

// LVGL 9 ilk renderdə ~10 KB stek istifadə edir; Arduino-nun standart loopTask steki 8 KB-dır
// -> "Stack canary watchpoint (loopTask)" ilə hər ~3 saniyədən bir yenidən başlama. Stek böyüdülür.
#ifdef SET_LOOP_TASK_STACK_SIZE
SET_LOOP_TASK_STACK_SIZE(32 * 1024);
#endif

// ----------------------------- Layout -------------------------------------
// Ekran: [baslik 30px] [sutun grafigi barsH] [ayirma cizgisi 12px] [spektrogram specH]
// barsH + specH = AVAIL. Ayirma cizgisi parmakla surukleniyor; "View" dugmesi 3 gorunum arasinda gecer.
static const int HEADER_H = 30;
static const int PLOT_TOP = 30;
static const int TICK_H = 12;
static const int PLOT_W = 320;
static const int AVAIL = LCD_H - PLOT_TOP - TICK_H;  // 198
static const int SNAP_PX = 14;                       // bu qeder kicik olsa tam gizlenir

// ----------------------------- Ayarlar (NVS-de saxlanilir) -----------------
struct Settings {
  uint32_t magic;
  int16_t barsH;      // 0..AVAIL
  int16_t lastSplit;  // "ikisi birden" gorunusundeki son bolgu
  uint8_t cmap;       // 0 Inferno, 1 Gray, 2 Jet, 3 Ice
  uint8_t colIdx;     // spektrogram suretini secir
  uint8_t autoGain;
  uint8_t bright;  // 0..3
  uint8_t peaks;
  float gain;
};
static const uint32_t SET_MAGIC = 0x5E770003;
static Settings g_set = { SET_MAGIC, 92, 92, 0, 1, 0, 0, 1, 0.0f };
static const uint8_t COL_FR[4] = { 1, 2, 4, 8 };
static const uint8_t BRIGHT[4] = { 255, 150, 70, 25 };
static const uint8_t BRIGHT_PCT[4] = { 100, 60, 30, 10 };
static const char* CMAP_NAME[4] = { "Inferno", "Gray", "Jet", "Ice" };
static inline int colFrames() {
  return COL_FR[g_set.colIdx];
}

// ----------------------------- Vəziyyət -----------------------------------
static lv_display_t* g_disp = nullptr;
static lv_indev_t* g_indev = nullptr;
static lv_obj_t* g_main = nullptr;
static lv_obj_t *g_cvBars = nullptr, *g_cvSpec = nullptr;
static lv_draw_buf_t s_dbBars, s_dbSpec;
static void *g_memBars = nullptr, *g_memSpec = nullptr;
static int g_cap = AVAIL;  // canvas bufer tutumu (sətir)
static int g_barsH = 92, g_specH = AVAIL - 92, g_tickY = 0, g_specY = 0;
static lv_obj_t *g_lblInfo1 = nullptr, *g_lblInfo2 = nullptr, *g_lblPause = nullptr;
static lv_obj_t *g_crossH = nullptr, *g_crossV = nullptr;
static lv_obj_t *g_tickBg = nullptr, *g_grip = nullptr, *g_divider = nullptr, *g_lblHz = nullptr;

static uint16_t g_pal[256];    // spektroqram rəng xəritəsi
static uint16_t g_barLut[64];  // sütun diaqramı: yaşıl->sarı->qırmızı
static uint8_t g_rowI0[AVAIL];
static float g_rowFr[AVAIL];

static float g_gainDb = 0;
static float g_autoRef = -100.0f;
static bool g_paused = false;
static bool g_touchOk = false;
static bool g_specDirty = false;
static bool g_wantCal = false;

static MelFrame g_last;
static float g_lastDb[MEL_BANDS];
static float g_barLvl[MEL_BANDS];
static float g_peakLvl[MEL_BANDS];
static uint8_t g_peakAge[MEL_BANDS];
static float g_acc[MEL_BANDS];
static int g_accN = 0;
static int8_t g_hist[PLOT_W][MEL_BANDS];  // spektroqram tarixçəsi (dB, tam ədəd)
static int g_histHead = 0;                // növbəti yazılacaq sütun (ən köhnə = head)

static const float TICK_HZ[] = { 100, 250, 500, 1000, 2000, 4000 };
static const char* TICK_TXT[] = { "100", "250", "500", "1k", "2k", "4k" };
static const int N_TICKS = sizeof(TICK_HZ) / sizeof(TICK_HZ[0]);
static int g_tickX[N_TICKS];
static float g_tickPos[N_TICKS];
static lv_obj_t *g_lblTX[N_TICKS], *g_lblTY[N_TICKS];

static Preferences g_prefs;
static void saveSettings();

// ----------------------------- Toxunma kalibri ----------------------------
struct TouchCal {
  uint32_t magic;
  uint8_t swap;  // 1 -> ekran X = xam Y
  float ax, bx, ay, by;
};
static const uint32_t CAL_MAGIC = 0xCA11B002;
static TouchCal g_cal = { CAL_MAGIC, 1, 1.0f, 0.0f, 1.0f, 0.0f };
static void mapTouch(uint16_t rx, uint16_t ry, int& x, int& y) {
  const float u = g_cal.swap ? ry : rx;
  const float v = g_cal.swap ? rx : ry;
  x = (int)lroundf(g_cal.ax * u + g_cal.bx);
  y = (int)lroundf(g_cal.ay * v + g_cal.by);
  if (x < 0) x = 0;
  if (x > LCD_W - 1) x = LCD_W - 1;
  if (y < 0) y = 0;
  if (y > LCD_H - 1) y = LCD_H - 1;
}

// ----------------------------- Köməkçilər ---------------------------------
static inline uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b) {
  return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}
static inline uint16_t* rowPtr(lv_draw_buf_t* b, int y) {
  return (uint16_t*)((uint8_t*)b->data + (size_t)y * b->header.stride);
}
static inline float lvlOf(float db) {
  float v = (db + g_gainDb - DB_FLOOR) / (DB_CEIL - DB_FLOOR);
  return v < 0 ? 0 : (v > 1 ? 1 : v);
}

static void fillPal(const CP* cp, int n) {
  for (int i = 0; i < 256; i++) {
    const float t = i / 255.0f;
    int k = 0;
    while (k < n - 2 && t > cp[k + 1].t) k++;
    float u = (t - cp[k].t) / (cp[k + 1].t - cp[k].t);
    if (u < 0) u = 0;
    if (u > 1) u = 1;
    g_pal[i] = rgb565((uint8_t)(cp[k].r + (cp[k + 1].r - cp[k].r) * u),
                      (uint8_t)(cp[k].g + (cp[k + 1].g - cp[k].g) * u),
                      (uint8_t)(cp[k].b + (cp[k + 1].b - cp[k].b) * u));
  }
}

static void buildSpecPalette(int idx) {
  static const CP inferno[] = { { 0.00f, 0, 0, 4 }, { 0.14f, 31, 12, 72 }, { 0.29f, 85, 15, 109 }, { 0.43f, 136, 34, 106 }, { 0.57f, 186, 54, 85 }, { 0.71f, 227, 89, 51 }, { 0.86f, 249, 140, 10 }, { 1.00f, 252, 255, 164 } };
  static const CP gray[] = { { 0.0f, 0, 0, 0 }, { 1.0f, 255, 255, 255 } };
  static const CP jet[] = { { 0.0f, 0, 0, 60 }, { 0.2f, 0, 60, 255 }, { 0.4f, 0, 220, 220 }, { 0.6f, 60, 255, 60 }, { 0.8f, 255, 230, 0 }, { 1.0f, 255, 30, 0 } };
  static const CP ice[] = { { 0.0f, 0, 0, 16 }, { 0.35f, 10, 40, 140 }, { 0.7f, 40, 180, 240 }, { 1.0f, 255, 255, 255 } };
  switch (idx) {
    case 1: fillPal(gray, 2); break;
    case 2: fillPal(jet, 6); break;
    case 3: fillPal(ice, 4); break;
    default: fillPal(inferno, 8); break;
  }
}

static void buildPalettes() {
  buildSpecPalette(g_set.cmap);
  for (int i = 0; i < 64; i++) {
    const float t = i / 63.0f;
    const uint8_t r = t < 0.5f ? (uint8_t)(t * 2 * 255) : 255;
    const uint8_t g = t < 0.5f ? 255 : (uint8_t)((1.0f - t) * 2 * 255);
    g_barLut[i] = rgb565(r, g, 0);
  }
}

static void buildRowMap() {
  for (int y = 0; y < g_specH; y++) {
    const float fb = g_specH > 1 ? (g_specH - 1 - y) * (MEL_BANDS - 1) / (float)(g_specH - 1) : 0.0f;
    int i0 = (int)fb;
    if (i0 > MEL_BANDS - 2) i0 = MEL_BANDS - 2;
    g_rowI0[y] = (uint8_t)i0;
    g_rowFr[y] = fb - i0;
  }
}

// ----------------------------- Çəkmə --------------------------------------
static void renderBars() {
  const int H = g_barsH;
  if (H <= 0) return;
  lv_draw_buf_t* b = &s_dbBars;
  for (int y = 0; y < H; y++) memset(rowPtr(b, y), 0, PLOT_W * 2);

  const uint16_t GRID = rgb565(44, 44, 52);
  for (int q = 1; q <= 3; q++) {  // üfüqi xətlər: 25/50/75 %
    const int y = H - 1 - (H * q) / 4;
    if (y < 0 || y >= H) continue;
    uint16_t* r = rowPtr(b, y);
    for (int x = 0; x < PLOT_W; x += 2) r[x] = GRID;
  }
  for (int t = 0; t < N_TICKS; t++) {  // şaquli tezlik xətləri
    const int x = g_tickX[t];
    if (x < 0 || x >= PLOT_W) continue;
    for (int y = 0; y < H; y += 2) rowPtr(b, y)[x] = GRID;
  }

  const int bw = PLOT_W / MEL_BANDS;
  const int den = H > 1 ? H - 1 : 1;
  for (int k = 0; k < MEL_BANDS; k++) {
    const int x0 = k * bw;
    const int h = (int)(g_barLvl[k] * H + 0.5f);
    for (int i = 0; i < h && i < H; i++) {
      uint16_t* r = rowPtr(b, H - 1 - i) + x0;
      const uint16_t c = g_barLut[(i * 63) / den];
      for (int x = 0; x < bw - 1; x++) r[x] = c;
    }
    if (g_set.peaks && H >= 4) {
      int ph = (int)(g_peakLvl[k] * (H - 1));
      if (ph > 0) {
        if (ph > H - 2) ph = H - 2;
        for (int d = 0; d < 2; d++) {
          uint16_t* r = rowPtr(b, H - 1 - ph - d) + x0;
          for (int x = 0; x < bw - 1; x++) r[x] = 0xFFFF;
        }
      }
    }
  }
}

static void paintColumn(int x, const float* db) {
  for (int y = 0; y < g_specH; y++) {
    const int i0 = g_rowI0[y];
    const float v = db[i0] + (db[i0 + 1] - db[i0]) * g_rowFr[y];
    rowPtr(&s_dbSpec, y)[x] = g_pal[(int)(lvlOf(v) * 255.0f + 0.5f)];
  }
}

static void pushColumn(const float* db) {
  if (g_specH > 0) {
    for (int y = 0; y < g_specH; y++) {
      uint16_t* r = rowPtr(&s_dbSpec, y);
      memmove(r, r + 1, (PLOT_W - 1) * 2);
    }
    paintColumn(PLOT_W - 1, db);
  }
  for (int k = 0; k < MEL_BANDS; k++) {
    long v = lroundf(db[k]);
    if (v < -127) v = -127;
    if (v > 127) v = 127;
    g_hist[g_histHead][k] = (int8_t)v;
  }
  g_histHead = (g_histHead + 1) % PLOT_W;
}

static void redrawAll() {
  float tmp[MEL_BANDS];
  if (g_specH > 0) {
    for (int x = 0; x < PLOT_W; x++) {
      const int idx = (g_histHead + x) % PLOT_W;
      for (int k = 0; k < MEL_BANDS; k++) tmp[k] = g_hist[idx][k];
      paintColumn(x, tmp);
    }
    lv_obj_invalidate(g_cvSpec);
  }
  for (int k = 0; k < MEL_BANDS; k++) {
    g_barLvl[k] = lvlOf(g_lastDb[k]);
    g_peakLvl[k] = g_barLvl[k];
  }
  if (g_barsH > 0) {
    renderBars();
    lv_obj_invalidate(g_cvBars);
  }
}

// ----------------------------- Layout tətbiqi -----------------------------
static int clampSplit(int v) {
  if (v < SNAP_PX) v = 0;
  if (v > AVAIL - SNAP_PX) v = AVAIL;
  const int lo = AVAIL - g_cap, hi = g_cap;
  if (v < lo) v = lo;
  if (v > hi) v = hi;
  return v;
}

static void bindCanvas(lv_obj_t* cv, lv_draw_buf_t* db, void* mem, int h) {
  lv_draw_buf_init(db, PLOT_W, h, LV_COLOR_FORMAT_RGB565, PLOT_W * 2, mem, (uint32_t)PLOT_W * g_cap * 2);
  lv_canvas_set_draw_buf(cv, db);
}

static void applyLayout(bool repaint) {
  const int oldBars = g_barsH;
  g_barsH = clampSplit(g_barsH);
  g_specH = AVAIL - g_barsH;
  g_tickY = PLOT_TOP + g_barsH;
  g_specY = g_tickY + TICK_H;
  if (g_barsH != oldBars || repaint) Serial.printf("[ui] bars=%d spec=%d\n", g_barsH, g_specH);

  if (g_barsH > 0) {
    bindCanvas(g_cvBars, &s_dbBars, g_memBars, g_barsH);
    lv_obj_set_pos(g_cvBars, 0, PLOT_TOP);
    lv_obj_set_hidden(g_cvBars, false);
  } else {
    lv_obj_set_hidden(g_cvBars, true);
  }
  if (g_specH > 0) {
    bindCanvas(g_cvSpec, &s_dbSpec, g_memSpec, g_specH);
    lv_obj_set_pos(g_cvSpec, 0, g_specY);
    lv_obj_set_hidden(g_cvSpec, false);
  } else {
    lv_obj_set_hidden(g_cvSpec, true);
  }
  buildRowMap();

  lv_obj_set_pos(g_tickBg, 0, g_tickY);
  const bool showX = g_barsH >= 16, showY = g_specH >= 60;
  for (int t = 0; t < N_TICKS; t++) {
    lv_obj_set_pos(g_lblTX[t], g_tickX[t] - 20, g_tickY);
    lv_obj_set_hidden(g_lblTX[t], !showX);
    int y = g_specY + (int)((g_specH - 1) * (1.0f - g_tickPos[t] / (float)(MEL_BANDS - 1))) - 6;
    lv_obj_set_pos(g_lblTY[t], 1, y);
    lv_obj_set_hidden(g_lblTY[t], !showY);
  }
  lv_obj_set_pos(g_lblHz, PLOT_W - 40, g_tickY);
  lv_obj_set_hidden(g_lblHz, !showX);
  lv_obj_set_pos(g_grip, 130, g_tickY + TICK_H / 2 - 2);

  int dy = g_tickY - 4;
  if (dy < 28) dy = 28;
  int bottom = g_tickY + TICK_H + 4;
  if (bottom > LCD_H) bottom = LCD_H;
  lv_obj_set_pos(g_divider, 0, dy);
  lv_obj_set_size(g_divider, PLOT_W, bottom - dy);

  lv_obj_set_size(g_crossV, 1, g_specH > 0 ? g_specH : 1);
  lv_obj_set_hidden(g_crossH, true);
  lv_obj_set_hidden(g_crossV, true);

  if (repaint) redrawAll();
  lv_obj_invalidate(lv_screen_active());
}

// ----------------------------- Kadr emalı ---------------------------------
static void handleFrame(const MelFrame& f) {
  g_last = f;
  memcpy(g_lastDb, f.db, sizeof(g_lastDb));

  if (g_set.autoGain) {  // ən güclü zolağı ~85% hündürlüyə gətir
    float mx = -200.0f;
    for (int k = 0; k < MEL_BANDS; k++) mx = fmaxf(mx, f.db[k]);
    g_autoRef += (mx > g_autoRef ? 0.4f : 0.01f) * (mx - g_autoRef);
    if (g_autoRef > -85.0f) {
      float target = DB_FLOOR + 0.85f * (DB_CEIL - DB_FLOOR) - g_autoRef;
      if (target > 30) target = 30;
      if (target < -30) target = -30;
      float d = target - g_gainDb;
      if (d > 0.3f) d = 0.3f;
      if (d < -0.3f) d = -0.3f;
      g_gainDb += d;
    }
  }

  for (int k = 0; k < MEL_BANDS; k++) {
    const float t = lvlOf(f.db[k]);
    g_barLvl[k] = (t >= g_barLvl[k]) ? t : fmaxf(t, g_barLvl[k] - 0.04f);
    if (t >= g_peakLvl[k]) {
      g_peakLvl[k] = t;
      g_peakAge[k] = 0;
    } else if (++g_peakAge[k] > 40) g_peakLvl[k] = fmaxf(t, g_peakLvl[k] - 0.01f);
    g_acc[k] += f.db[k];
  }
  if (++g_accN >= colFrames()) {
    for (int k = 0; k < MEL_BANDS; k++) g_acc[k] /= g_accN;
    pushColumn(g_acc);
    memset(g_acc, 0, sizeof(g_acc));
    g_accN = 0;
    g_specDirty = true;
  }
}

static void updateInfo(bool force) {
  static uint32_t lastMs = 0;
  if (!force && millis() - lastMs < 250) return;
  lastMs = millis();
  if (g_paused && !force) return;
  lv_label_set_text_fmt(g_lblInfo1, "Peak %d Hz  %d dB", (int)lroundf(g_last.peakHz), (int)lroundf(g_last.peakDb));
  lv_label_set_text_fmt(g_lblInfo2, "RMS %d  Gain %+d%s", (int)lroundf(g_last.rmsDb), (int)lroundf(g_gainDb), g_set.autoGain ? " A" : "");
}

static void pumpFrames() {
  if (!g_melQueue) return;
  MelFrame f;
  bool got = false;
  while (xQueueReceive(g_melQueue, &f, 0) == pdTRUE) {
    if (g_paused) continue;  // pauzada kadrlar atılır
    handleFrame(f);
    got = true;
  }
  if (got) {
    if (g_barsH > 0) {
      renderBars();
      lv_obj_invalidate(g_cvBars);
    }
    if (g_specDirty) {
      if (g_specH > 0) lv_obj_invalidate(g_cvSpec);
      g_specDirty = false;
    }
    updateInfo(false);
  }
}

// ----------------------------- Ayarlar saxla/yüklə -------------------------
static void saveSettings() {
  g_set.barsH = (int16_t)g_barsH;
  g_set.gain = g_gainDb;
  g_prefs.putBytes("set", &g_set, sizeof(g_set));
}

static void loadSettings() {
  Settings t;
  if (g_prefs.getBytes("set", &t, sizeof(t)) == sizeof(t) && t.magic == SET_MAGIC && t.barsH >= 0 && t.barsH <= AVAIL && t.lastSplit >= SNAP_PX && t.lastSplit <= AVAIL - SNAP_PX && t.cmap < 4 && t.colIdx < 4 && t.bright < 4)
    g_set = t;
  g_barsH = g_set.barsH;
  g_gainDb = g_set.gain;
}

static void setBrightness() {
  ledcWrite(PIN_LCD_BL, BRIGHT[g_set.bright]);
}

// ----------------------------- Hadisələr ----------------------------------
static lv_obj_t *g_menu = nullptr, *g_lMenu[5];

static void refreshMenu() {
  const int secs = (int)(PLOT_W * colFrames() * (float)HOP_SIZE / SAMPLE_RATE + 0.5f);
  lv_label_set_text_fmt(g_lMenu[0], "Color: %s", CMAP_NAME[g_set.cmap]);
  lv_label_set_text_fmt(g_lMenu[1], "Time: %d s", secs);
  lv_label_set_text_fmt(g_lMenu[2], "Auto gain: %s", g_set.autoGain ? "On" : "Off");
  lv_label_set_text_fmt(g_lMenu[3], "Light: %d%%", BRIGHT_PCT[g_set.bright]);
  lv_label_set_text_fmt(g_lMenu[4], "Peaks: %s", g_set.peaks ? "On" : "Off");
}

static void hideCross() {
  lv_obj_set_hidden(g_crossH, true);
  lv_obj_set_hidden(g_crossV, true);
}

static void onGain(lv_event_t* e) {
  const float step = (float)(intptr_t)lv_event_get_user_data(e) * GAIN_STEP_DB;
  g_gainDb += step;
  if (g_gainDb > 30) g_gainDb = 30;
  if (g_gainDb < -30) g_gainDb = -30;
  g_set.autoGain = 0;  // əl ilə düzəliş avtomatik gain-i söndürür
  refreshMenu();
  redrawAll();
  updateInfo(true);
  saveSettings();
}

static void onPause(lv_event_t*) {
  g_paused = !g_paused;
  lv_label_set_text(g_lblPause, g_paused ? "Run" : "Pause");
  if (g_paused) {
    lv_label_set_text(g_lblInfo1, "PAUSED");
    lv_label_set_text(g_lblInfo2, g_specH > 0 ? "touch spectrogram" : "press Run");
  } else {
    hideCross();
    if (g_melQueue) xQueueReset(g_melQueue);
    updateInfo(true);
  }
}

// View: ikisi birden -> yalniz spektroqram -> yalniz sutunlar -> ikisi birden
static void onView(lv_event_t*) {
  if (g_barsH > 0 && g_barsH < AVAIL) {
    g_set.lastSplit = (int16_t)g_barsH;
    g_barsH = 0;
  } else if (g_barsH == 0) g_barsH = AVAIL;
  else g_barsH = g_set.lastSplit;
  lv_obj_set_hidden(g_menu, true);
  applyLayout(true);
  saveSettings();
}

static void onSet(lv_event_t*) {
  const bool wasHidden = lv_obj_has_flag(g_menu, LV_OBJ_FLAG_HIDDEN);
  if (wasHidden) refreshMenu();
  lv_obj_set_hidden(g_menu, !wasHidden);
}

static void onDivider(lv_event_t* e) {
  const lv_event_code_t c = lv_event_get_code(e);
  if (c == LV_EVENT_PRESSING) {
    lv_point_t p;
    lv_indev_get_point(lv_indev_active(), &p);
    const int want = clampSplit(p.y - PLOT_TOP - TICK_H / 2);
    if (want != g_barsH && (abs(want - g_barsH) >= 2 || want == 0 || want == AVAIL)) {
      g_barsH = want;
      applyLayout(true);
    }
  } else if (c == LV_EVENT_RELEASED || c == LV_EVENT_PRESS_LOST) {
    if (g_barsH > 0 && g_barsH < AVAIL) g_set.lastSplit = (int16_t)g_barsH;
    saveSettings();
  }
}

static void onMenuItem(lv_event_t* e) {
  const int id = (int)(intptr_t)lv_event_get_user_data(e);
  switch (id) {
    case 0:
      g_set.cmap = (g_set.cmap + 1) & 3;
      buildSpecPalette(g_set.cmap);
      redrawAll();
      break;
    case 1:
      g_set.colIdx = (g_set.colIdx + 1) & 3;
      memset(g_acc, 0, sizeof(g_acc));
      g_accN = 0;
      break;
    case 2:
      g_set.autoGain ^= 1;
      g_autoRef = -100.0f;
      break;
    case 3:
      g_set.bright = (g_set.bright + 1) & 3;
      setBrightness();
      break;
    case 4:
      g_set.peaks ^= 1;
      redrawAll();
      break;
    case 5:
      if (g_touchOk) {
        g_wantCal = true;
        lv_obj_set_hidden(g_menu, true);
      }
      break;
    case 6:
      {  // standart ayarlar
        g_set = Settings{ SET_MAGIC, 92, 92, 0, 1, 0, 0, 1, 0.0f };
        g_gainDb = 0;
        g_barsH = 92;
        buildSpecPalette(0);
        setBrightness();
        applyLayout(true);
        break;
      }
    default: lv_obj_set_hidden(g_menu, true); break;
  }
  refreshMenu();
  updateInfo(true);
  saveSettings();
}

static void onSpecTouch(lv_event_t*) {
  if (!g_paused || g_specH < 2) return;
  lv_point_t p;
  lv_indev_get_point(lv_indev_active(), &p);
  int x = p.x, y = p.y - g_specY;
  if (x < 0) x = 0;
  if (x > PLOT_W - 1) x = PLOT_W - 1;
  if (y < 0) y = 0;
  if (y > g_specH - 1) y = g_specH - 1;

  const int band = (int)lroundf((g_specH - 1 - y) * (MEL_BANDS - 1) / (float)(g_specH - 1));
  const int ageCols = PLOT_W - 1 - x;
  const int idx = (g_histHead - 1 - ageCols + 2 * PLOT_W) % PLOT_W;
  const float secs = ageCols * colFrames() * (float)HOP_SIZE / SAMPLE_RATE;

  lv_label_set_text_fmt(g_lblInfo1, "t -%d.%d s  f %d Hz", (int)secs, (int)(secs * 10) % 10, (int)lroundf(g_mel.bandCenterHz(band)));
  lv_label_set_text_fmt(g_lblInfo2, "%d dB  (band %d)", (int)g_hist[idx][band], band);

  lv_obj_set_pos(g_crossV, x, g_specY);
  lv_obj_set_pos(g_crossH, 0, g_specY + y);
  lv_obj_set_hidden(g_crossH, false);
  lv_obj_set_hidden(g_crossV, false);
}

// ----------------------------- LVGL sürücü callback-ləri ------------------
static uint32_t tickCb() {
  return millis();
}

static void flushCb(lv_display_t* d, const lv_area_t* a, uint8_t* px) {
  const uint32_t n = (uint32_t)(a->x2 - a->x1 + 1) * (a->y2 - a->y1 + 1);
  uint16_t* p = (uint16_t*)px;
  for (uint32_t i = 0; i < n; i++) p[i] = __builtin_bswap16(p[i]);  // ILI9341 big-endian gözləyir
  lcdPushArea(a->x1, a->y1, a->x2, a->y2, px);
  lv_display_flush_ready(d);
}

static void touchReadCb(lv_indev_t*, lv_indev_data_t* data) {
  static int lx = 0, ly = 0;
  uint16_t rx, ry;
  if (g_touchOk && ftRead(rx, ry)) {
    mapTouch(rx, ry, lx, ly);
    data->state = LV_INDEV_STATE_PRESSED;
  } else {
    data->state = LV_INDEV_STATE_RELEASED;
  }
  data->point.x = lx;
  data->point.y = ly;
}

static void lvglInit() {
  lv_init();
  lv_tick_set_cb(tickCb);
  g_disp = lv_display_create(LCD_W, LCD_H);

  const size_t bufBytes = LCD_W * 20 * 2;  // 20 sətirlik hissəvi bufer x2
  void* b1 = heap_caps_aligned_alloc(64, bufBytes, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
  void* b2 = heap_caps_aligned_alloc(64, bufBytes, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
  if (!b1 || !b2) {
    Serial.println("[ui] XETA: LVGL bufer ayrilmadi");
    for (;;) delay(1000);
  }
  lv_display_set_flush_cb(g_disp, flushCb);
  lv_display_set_buffers(g_disp, b1, b2, bufBytes, LV_DISPLAY_RENDER_MODE_PARTIAL);

  g_indev = lv_indev_create();
  lv_indev_set_type(g_indev, LV_INDEV_TYPE_POINTER);
  lv_indev_set_read_cb(g_indev, touchReadCb);
}

// ----------------------------- UI qurulması -------------------------------
static lv_obj_t* mkLabel(const char* txt, int x, int y, int w, lv_text_align_t al, uint32_t color, bool bg) {
  lv_obj_t* l = lv_label_create(g_main);
  lv_label_set_text(l, txt);
  lv_obj_set_pos(l, x, y);
  lv_obj_set_width(l, w);
  lv_obj_set_clickable(l, false);
  lv_obj_set_style_text_font(l, &lv_font_montserrat_12, 0);
  lv_obj_set_style_text_color(l, lv_color_hex(color), 0);
  lv_obj_set_style_text_align(l, al, 0);
  if (bg) {
    lv_obj_set_style_bg_color(l, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(l, LV_OPA_50, 0);
  }
  return l;
}

static lv_obj_t* mkBtn(lv_obj_t* parent, int x, int y, int w, int h, const char* txt, lv_event_cb_t cb, void* ud, lv_obj_t** lblOut) {
  lv_obj_t* b = lv_button_create(parent);
  lv_obj_set_pos(b, x, y);
  lv_obj_set_size(b, w, h);
  lv_obj_set_style_pad_all(b, 0, 0);
  lv_obj_t* l = lv_label_create(b);
  lv_label_set_text(l, txt);
  lv_obj_center(l);
  lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, ud);
  if (lblOut) *lblOut = l;
  return b;
}

static lv_obj_t* mkBox(int w, int h, uint32_t color, lv_opa_t opa, int radius) {
  lv_obj_t* o = lv_obj_create(g_main);
  lv_obj_set_size(o, w, h);
  lv_obj_set_style_radius(o, radius, 0);
  lv_obj_set_style_border_width(o, 0, 0);
  lv_obj_set_style_pad_all(o, 0, 0);
  lv_obj_set_style_bg_color(o, lv_color_hex(color), 0);
  lv_obj_set_style_bg_opa(o, opa, 0);
  lv_obj_set_clickable(o, false);
  lv_obj_set_scrollable(o, false);
  return o;
}

static lv_obj_t* mkCanvas(lv_draw_buf_t* db, void* mem) {
  lv_draw_buf_init(db, PLOT_W, 1, LV_COLOR_FORMAT_RGB565, PLOT_W * 2, mem, (uint32_t)PLOT_W * g_cap * 2);
  lv_obj_t* c = lv_canvas_create(g_main);
  lv_canvas_set_draw_buf(c, db);
  lv_obj_set_pos(c, 0, 0);
  return c;
}

static bool allocCanvasMem() {
  // lv_draw_buf_create() bu kartda NULL qaytarirdi -> yaddasi ozumuz ayiririq (evvel PSRAM, sonra daxili RAM).
  for (int cap = AVAIL; cap >= 72; cap -= 24) {
    const size_t bytes = (size_t)PLOT_W * cap * 2;
    void* a = heap_caps_aligned_alloc(64, bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!a) a = heap_caps_aligned_alloc(64, bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!a) continue;
    void* b = heap_caps_aligned_alloc(64, bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!b) b = heap_caps_aligned_alloc(64, bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!b) {
      heap_caps_free(a);
      continue;
    }
    memset(a, 0, bytes);
    memset(b, 0, bytes);
    g_memBars = a;
    g_memSpec = b;
    g_cap = cap;
    Serial.printf("[ui] canvas tutumu: %d setir (2 x %u bayt)\n", cap, (unsigned)bytes);
    return true;
  }
  return false;
}

static void buildUi() {
  if (!allocCanvasMem()) {
    Serial.printf("[ui] XETA: canvas yaddasi ayrilmadi. Bos heap=%u, PSRAM=%u\n", (unsigned)esp_get_free_heap_size(),
                  (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
    for (;;) delay(1000);
  }

  g_main = lv_screen_active();
  lv_obj_set_style_bg_color(g_main, lv_color_black(), 0);
  lv_obj_set_style_bg_opa(g_main, LV_OPA_COVER, 0);
  lv_obj_set_style_pad_all(g_main, 0, 0);
  lv_obj_set_scrollable(g_main, false);

  // --- başlıq ---
  mkBtn(g_main, 2, 2, 28, 26, "-", onGain, (void*)(intptr_t)-1, nullptr);
  mkBtn(g_main, 32, 2, 28, 26, "+", onGain, (void*)(intptr_t)1, nullptr);
  mkBtn(g_main, 62, 2, 50, 26, "Pause", onPause, nullptr, &g_lblPause);
  mkBtn(g_main, 114, 2, 40, 26, "View", onView, nullptr, nullptr);
  mkBtn(g_main, 156, 2, 34, 26, "Set", onSet, nullptr, nullptr);
  g_lblInfo1 = mkLabel("Mel spectrum", 194, 2, 124, LV_TEXT_ALIGN_LEFT, 0xFFFFFF, false);
  g_lblInfo2 = mkLabel("starting...", 194, 16, 124, LV_TEXT_ALIGN_LEFT, 0xB0B0B0, false);

  // --- qrafiklər ---
  g_cvBars = mkCanvas(&s_dbBars, g_memBars);
  g_cvSpec = mkCanvas(&s_dbSpec, g_memSpec);
  lv_obj_set_clickable(g_cvSpec, true);
  lv_obj_add_event_cb(g_cvSpec, onSpecTouch, LV_EVENT_PRESSED, nullptr);
  lv_obj_add_event_cb(g_cvSpec, onSpecTouch, LV_EVENT_PRESSING, nullptr);

  // --- ayırma xətti + tezlik işarələri ---
  g_tickBg = mkBox(PLOT_W, TICK_H, 0x161B22, LV_OPA_COVER, 0);
  const int bw = PLOT_W / MEL_BANDS;
  for (int t = 0; t < N_TICKS; t++) {
    g_tickPos[t] = g_mel.bandPosOfHz(TICK_HZ[t]);
    g_tickX[t] = (int)((g_tickPos[t] + 0.5f) * bw);
    g_lblTX[t] = mkLabel(TICK_TXT[t], 0, 0, 40, LV_TEXT_ALIGN_CENTER, 0x9AA0AA, false);
    g_lblTY[t] = mkLabel(TICK_TXT[t], 0, 0, 26, LV_TEXT_ALIGN_LEFT, 0xFFFFFF, true);
  }
  g_lblHz = mkLabel("Hz", 0, 0, 38, LV_TEXT_ALIGN_RIGHT, 0x9AA0AA, false);
  g_grip = mkBox(28, 4, 0x8A93A3, LV_OPA_COVER, 2);

  g_crossH = mkBox(PLOT_W, 1, 0xFFFFFF, LV_OPA_70, 0);
  g_crossV = mkBox(1, AVAIL, 0xFFFFFF, LV_OPA_70, 0);
  lv_obj_set_hidden(g_crossH, true);
  lv_obj_set_hidden(g_crossV, true);

  // sürüklənən ayırma zonası (şəffaf)
  g_divider = mkBox(PLOT_W, 20, 0x000000, LV_OPA_TRANSP, 0);
  lv_obj_set_clickable(g_divider, true);
  lv_obj_add_event_cb(g_divider, onDivider, LV_EVENT_PRESSING, nullptr);
  lv_obj_add_event_cb(g_divider, onDivider, LV_EVENT_RELEASED, nullptr);
  lv_obj_add_event_cb(g_divider, onDivider, LV_EVENT_PRESS_LOST, nullptr);

  // --- ayarlar menyusu ---
  g_menu = lv_obj_create(g_main);
  lv_obj_set_pos(g_menu, 0, PLOT_TOP);
  lv_obj_set_size(g_menu, PLOT_W, LCD_H - PLOT_TOP);
  lv_obj_set_style_radius(g_menu, 0, 0);
  lv_obj_set_style_border_width(g_menu, 0, 0);
  lv_obj_set_style_pad_all(g_menu, 0, 0);
  lv_obj_set_style_bg_color(g_menu, lv_color_hex(0x0E1218), 0);
  lv_obj_set_style_bg_opa(g_menu, LV_OPA_COVER, 0);
  lv_obj_set_scrollable(g_menu, false);
  const char* mt[8] = { "", "", "", "", "", "Touch calib.", "Defaults", "Close" };
  for (int i = 0; i < 8; i++) {
    const int col = i & 1, row = i >> 1;
    lv_obj_t* lbl = nullptr;
    mkBtn(g_menu, 8 + col * 156, 8 + row * 48, 148, 38, mt[i], onMenuItem, (void*)(intptr_t)i, &lbl);
    if (i < 5) g_lMenu[i] = lbl;
  }
  lv_obj_set_hidden(g_menu, true);

  memset(g_hist, -127, sizeof(g_hist));
  for (int k = 0; k < MEL_BANDS; k++) g_lastDb[k] = -127;
  g_specH = AVAIL - g_barsH;
  applyLayout(true);
  refreshMenu();
}

// ----------------------------- Toxunma sihirbazı --------------------------
static void waitTap(uint16_t& rx, uint16_t& ry) {
  uint16_t x, y;
  while (ftRead(x, y)) {
    lv_timer_handler();
    delay(10);
  }  // əvvəlcə buraxılsın
  while (!ftRead(x, y)) {
    lv_timer_handler();
    delay(10);
  }  // toxunuş gözlə
  uint32_t sx = x, sy = y, n = 1;
  const uint32_t t0 = millis();
  while (millis() - t0 < 250 && ftRead(x, y)) {
    sx += x;
    sy += y;
    n++;
    delay(10);
  }
  rx = sx / n;
  ry = sy / n;
  while (ftRead(x, y)) {
    lv_timer_handler();
    delay(10);
  }  // yenidən buraxılsın
}

static void touchWizard() {
  lv_obj_t* scr = lv_obj_create(nullptr);
  lv_obj_set_style_bg_color(scr, lv_color_black(), 0);
  lv_obj_set_scrollable(scr, false);
  lv_obj_t* lbl = lv_label_create(scr);
  lv_obj_set_style_text_color(lbl, lv_color_white(), 0);
  lv_obj_set_style_text_align(lbl, LV_TEXT_ALIGN_CENTER, 0);
  lv_obj_align(lbl, LV_ALIGN_CENTER, 0, 0);

  lv_obj_t* ch = lv_obj_create(scr);
  lv_obj_t* cv = lv_obj_create(scr);
  lv_obj_t* arr[2] = { ch, cv };
  for (int i = 0; i < 2; i++) {
    lv_obj_set_style_radius(arr[i], 0, 0);
    lv_obj_set_style_border_width(arr[i], 0, 0);
    lv_obj_set_style_pad_all(arr[i], 0, 0);
    lv_obj_set_style_bg_color(arr[i], lv_color_hex(0x00FF00), 0);
    lv_obj_set_scrollable(arr[i], false);
  }
  lv_obj_set_size(ch, 31, 3);
  lv_obj_set_size(cv, 3, 31);
  lv_screen_load(scr);

  const int P[2][2] = { { 24, 24 }, { 295, 215 } };
  uint16_t rx[2], ry[2];
  for (int i = 0; i < 2; i++) {
    lv_label_set_text_fmt(lbl, "TOUCH THE GREEN CROSS  %d/2", i + 1);
    lv_obj_set_pos(ch, P[i][0] - 15, P[i][1] - 1);
    lv_obj_set_pos(cv, P[i][0] - 1, P[i][1] - 15);
    lv_timer_handler();
    waitTap(rx[i], ry[i]);
  }

  const float dX = fabsf((float)rx[1] - rx[0]), dY = fabsf((float)ry[1] - ry[0]);
  g_cal.magic = CAL_MAGIC;
  g_cal.swap = dY > dX ? 1 : 0;
  const float u0 = g_cal.swap ? ry[0] : rx[0], u1 = g_cal.swap ? ry[1] : rx[1];
  const float v0 = g_cal.swap ? rx[0] : ry[0], v1 = g_cal.swap ? rx[1] : ry[1];
  if (fabsf(u1 - u0) > 20 && fabsf(v1 - v0) > 20) {
    g_cal.ax = (P[1][0] - P[0][0]) / (u1 - u0);
    g_cal.bx = P[0][0] - g_cal.ax * u0;
    g_cal.ay = (P[1][1] - P[0][1]) / (v1 - v0);
    g_cal.by = P[0][1] - g_cal.ay * v0;
    g_prefs.putBytes("cal", &g_cal, sizeof(g_cal));
    Serial.printf("[touch] kalibr: swap=%d ax=%.3f bx=%.1f ay=%.3f by=%.1f (saxlanıldı)\n", g_cal.swap, g_cal.ax, g_cal.bx, g_cal.ay, g_cal.by);
  } else {
    Serial.println("[touch] kalibr uğursuz oldu (nöqtələr çox yaxındır), təkrar cəhd edin");
  }
  lv_screen_load(g_main);
  lv_obj_delete(scr);
  lv_timer_handler();
}

// ----------------------------- setup / loop -------------------------------
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\n=== Mel Spektrum | ES3C28P | LVGL 9.6 ===");
  Serial.printf("[mem] heap=%u PSRAM=%u\n", (unsigned)esp_get_free_heap_size(), (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));

  pinMode(PIN_AMP_EN, OUTPUT);
  digitalWrite(PIN_AMP_EN, HIGH);  // hoparlör gücləndiricisini söndür (geri əlaqə olmasın)
  pinMode(PIN_BOOT, INPUT_PULLUP);

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 400000);
  g_mel.begin();

  g_prefs.begin("melspec", false);
  const bool haveCal = g_prefs.getBytes("cal", &g_cal, sizeof(g_cal)) == sizeof(g_cal) && g_cal.magic == CAL_MAGIC;
  if (!haveCal) g_cal = { CAL_MAGIC, 1, 1.0f, 0.0f, 1.0f, 0.0f };
  loadSettings();

  lcdBegin();
  ledcAttach(PIN_LCD_BL, 5000, 8);  // parlaqliq PWM ilə
  setBrightness();
  lcdColorTest();  // soldan sağa: QIRMIZI, YAŞIL, MAVİ görünməlidir
  delay(700);

  lvglInit();
  buildPalettes();
  buildUi();
  lv_timer_handler();

  g_touchOk = ftBegin(Wire);
  Serial.printf("[touch] FT6336G: %s\n", g_touchOk ? "tapıldı" : "tapılmadı (ES3N28P?)");
  if (g_touchOk && !haveCal) touchWizard();

  const bool ok = audioBegin(Wire);
  if (!ok) {
    lv_label_set_text(g_lblInfo1, "AUDIO INIT FAILED");
    lv_label_set_text(g_lblInfo2, "see Serial monitor");
    return;
  }
  if (!g_audio.micAlive) {
    lv_label_set_text(g_lblInfo1, "NO MIC SIGNAL");
    lv_label_set_text(g_lblInfo2, "check Serial monitor");
  } else {
    lv_label_set_text_fmt(g_lblInfo1, "Mic OK  DIN IO%d  %s", g_audio.dinPin, g_audio.channel ? "R" : "L");
  }
  audioStartTask();
}

void loop() {
  // BOOT 1.5 san basılı -> toxunma kalibrini təkrarla
  static uint32_t holdStart = 0;
  static bool armed = true;
  if (digitalRead(PIN_BOOT) == LOW) {
    if (!holdStart) holdStart = millis();
    if (armed && g_touchOk && millis() - holdStart > 1500) {
      armed = false;
      g_wantCal = true;
    }
  } else {
    holdStart = 0;
    armed = true;
  }
  if (g_wantCal && g_touchOk) {  // menyudan və ya BOOT-dan; LVGL hadisəsinin xaricində icra olunur
    g_wantCal = false;
    touchWizard();
    lv_obj_invalidate(lv_screen_active());
  }

  pumpFrames();
  uint32_t d = lv_timer_handler();
  if (d < 2) d = 2;
  if (d > 8) d = 8;
  delay(d);
}

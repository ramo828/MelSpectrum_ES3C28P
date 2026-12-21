// ============================================================================
//  app_config.h  -  ES3C28P (2.8" ESP32-S3 IPS) üçün Mel Spektrum layihəsi
//  Bütün pinlər və tənzimlənə bilən parametrlər burada toplanıb.
//  Pin mənbəyi: LCDWIKI ES3C28P/ES3N28P rəsmi sənədləri.
// ============================================================================
#pragma once

// ---------------------------------------------------------------------------
//  1) PİNLƏR
// ---------------------------------------------------------------------------
// Ortaq I2C (toxunma FT6336G + audio kodek ES8311)
#define PIN_I2C_SDA      16
#define PIN_I2C_SCL      15

// Toxunmatik ekran (FT6336G)
#define PIN_TP_RST       18
#define PIN_TP_INT       17
#define FT6336_ADDR      0x38

// LCD (ILI9341V, 4-xətli SPI). RST pini ESP32-S3-ün EN pini ilə ortaqdır.
#define PIN_LCD_CS       10
#define PIN_LCD_DC       46
#define PIN_LCD_SCK      12
#define PIN_LCD_MOSI     11
#define PIN_LCD_MISO     13
#define PIN_LCD_BL       45

// Audio (I2S + ES8311)
#define PIN_I2S_MCLK     4
#define PIN_I2S_BCLK     5
#define PIN_I2S_WS       7
#define PIN_I2S_DIN_A    6    // rəsmi sənədə görə mikrofon datası (I2S_DI)
#define PIN_I2S_DIN_B    8    // bəzi mənbələrdə tərsinə yazılıb -> avtomatik yoxlanılır
#define PIN_AMP_EN       1    // gücləndirici: LOW = aktiv, HIGH = söndürülü
#define PIN_BOOT         0

// ---------------------------------------------------------------------------
//  2) AUDIO / MİKROFON
// ---------------------------------------------------------------------------
#define SAMPLE_RATE      16000   // Hz. MCLK = 256 x SAMPLE_RATE olaraq ESP32-dən verilir
#define ES8311_MIC_GAIN  7       // 0..7  ->  0,6,12,...,42 dB analoq PGA gücləndirməsi
#define ES8311_I2C_ADDR  0x00    // 0 = avtomatik (0x18 və 0x19 yoxlanılır)
#define MIC_DIN_PIN      0       // 0 = avtomatik (6 və 8 yoxlanılır), və ya 6 / 8 sabit
#define MIC_CHANNEL      0       // 0 = avtomatik, 1 = sol, 2 = sağ

// ---------------------------------------------------------------------------
//  3) MEL SPEKTRUM (DSP)
// ---------------------------------------------------------------------------
#define FFT_SIZE         1024    // 2-nin qüvvəti. 1024 @16kHz = 64 ms pəncərə
#define HOP_SIZE         256     // hər 16 ms-də yeni kadr (75% üst-üstə düşmə)
#define MEL_BANDS        40      // mel zolaqlarının sayı
#define MEL_FMIN_HZ      60.0f
#define MEL_FMAX_HZ      8000.0f // SAMPLE_RATE/2-dən böyük ola bilməz
#define MEL_NORM_AREA    1       // 1 = zolaqdakı orta güc (librosa 'slaney' tipi), 0 = pik=1 üçbucaq
#define MEL_TILT_DB_OCT  3.0f    // yüksək tezliklər üçün dB/oktava yüksəltmə (0 = söndür)

// Ekranda göstərilən dB aralığı (dBFS, 0 dBFS = tam şkala sinus)
#define DB_FLOOR        -100.0f
#define DB_CEIL         -30.0f
#define GAIN_STEP_DB     3.0f    // "+" / "-" düymələrinin addımı

// Spektroqramda bir sütuna neçə DSP kadrı ortalanır (2 -> ~31 sütun/s -> ~10 s pəncərə)
#define SPEC_FRAMES_PER_COL 2

// ---------------------------------------------------------------------------
//  4) EKRAN
// ---------------------------------------------------------------------------
#define LCD_W            320     // landşaft rejimi
#define LCD_H            240
#define LCD_SPI_HZ       40000000
#define LCD_MADCTL       0x28    // landşaft. Şəkil tərsdirsə 0xE8 yoxlayın
#define LCD_INVERT       1       // IPS panellər üçün 1. Rənglər tərsdirsə (qara<->ağ) 0 edin

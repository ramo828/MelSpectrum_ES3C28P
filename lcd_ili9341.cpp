// ============================================================================
//  lcd_ili9341.cpp
//  ILI9341V ilkin ardıcıllığı standart ILI9341 ardıcıllığına əsaslanır.
//  Panel IPS olduğundan inversiya (0x21) default olaraq açıqdır (LCD_INVERT).
// ============================================================================
#include "lcd_ili9341.h"
#include "app_config.h"
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include <string.h>
#include <initializer_list>

#define LCD_HOST        SPI2_HOST
#define LCD_MAX_XFER    16384

static spi_device_handle_t s_spi = nullptr;
static uint8_t s_cmdBuf[40] __attribute__((aligned(4)));      // DMA üçün DRAM bufer
static uint8_t s_lineBuf[LCD_W * 2] __attribute__((aligned(4)));

static void spiSend(const void* data, size_t len, bool isData) {
  if (!len) return;
  spi_transaction_t t;
  memset(&t, 0, sizeof(t));
  t.length = len * 8;
  t.tx_buffer = data;
  gpio_set_level((gpio_num_t)PIN_LCD_DC, isData ? 1 : 0);
  spi_device_transmit(s_spi, &t);
}

static void lcdCmd(uint8_t c) {
  s_cmdBuf[0] = c;
  spiSend(s_cmdBuf, 1, false);
}

static void lcdData(const uint8_t* d, size_t n) {
  if (n > sizeof(s_cmdBuf)) n = sizeof(s_cmdBuf);
  memcpy(s_cmdBuf, d, n);
  spiSend(s_cmdBuf, n, true);
}

static void lcdCmdData(uint8_t c, std::initializer_list<uint8_t> d) {
  lcdCmd(c);
  uint8_t i = 0;
  for (uint8_t v : d) s_cmdBuf[i++] = v;
  spiSend(s_cmdBuf, i, true);
}

static void lcdWindow(int x0, int y0, int x1, int y1) {
  lcdCmdData(0x2A, {(uint8_t)(x0 >> 8), (uint8_t)x0, (uint8_t)(x1 >> 8), (uint8_t)x1});
  lcdCmdData(0x2B, {(uint8_t)(y0 >> 8), (uint8_t)y0, (uint8_t)(y1 >> 8), (uint8_t)y1});
  lcdCmd(0x2C);
}

void lcdSetBacklight(bool on) { gpio_set_level((gpio_num_t)PIN_LCD_BL, on ? 1 : 0); }

void lcdBegin() {
  gpio_config_t io;
  memset(&io, 0, sizeof(io));
  io.mode = GPIO_MODE_OUTPUT;
  io.pin_bit_mask = (1ULL << PIN_LCD_DC) | (1ULL << PIN_LCD_BL);
  gpio_config(&io);
  lcdSetBacklight(false);

  spi_bus_config_t bus;
  memset(&bus, 0, sizeof(bus));
  bus.mosi_io_num = PIN_LCD_MOSI;
  bus.miso_io_num = -1;
  bus.sclk_io_num = PIN_LCD_SCK;
  bus.quadwp_io_num = -1;
  bus.quadhd_io_num = -1;
  bus.max_transfer_sz = LCD_MAX_XFER;
  spi_bus_initialize(LCD_HOST, &bus, SPI_DMA_CH_AUTO);

  spi_device_interface_config_t dev;
  memset(&dev, 0, sizeof(dev));
  dev.clock_speed_hz = LCD_SPI_HZ;
  dev.mode = 0;
  dev.spics_io_num = PIN_LCD_CS;
  dev.queue_size = 4;
  spi_bus_add_device(LCD_HOST, &dev, &s_spi);

  // --- ILI9341 başlatma ---
  lcdCmd(0x01);                                  // proqram reseti
  delay(150);
  lcdCmdData(0xEF, {0x03, 0x80, 0x02});
  lcdCmdData(0xCF, {0x00, 0xC1, 0x30});
  lcdCmdData(0xED, {0x64, 0x03, 0x12, 0x81});
  lcdCmdData(0xE8, {0x85, 0x00, 0x78});
  lcdCmdData(0xCB, {0x39, 0x2C, 0x00, 0x34, 0x02});
  lcdCmdData(0xF7, {0x20});
  lcdCmdData(0xEA, {0x00, 0x00});
  lcdCmdData(0xC0, {0x23});                      // güc 1
  lcdCmdData(0xC1, {0x10});                      // güc 2
  lcdCmdData(0xC5, {0x3E, 0x28});                // VCOM
  lcdCmdData(0xC7, {0x86});
  lcdCmdData(0x36, {LCD_MADCTL});                // yönləndirmə
  lcdCmdData(0x37, {0x00});
  lcdCmdData(0x3A, {0x55});                      // 16-bit RGB565
  lcdCmdData(0xB1, {0x00, 0x18});                // kadr tezliyi
  lcdCmdData(0xB6, {0x08, 0x82, 0x27});
  lcdCmdData(0xF2, {0x00});
  lcdCmdData(0x26, {0x01});
  lcdCmdData(0xE0, {0x0F, 0x31, 0x2B, 0x0C, 0x0E, 0x08, 0x4E, 0xF1, 0x37, 0x07, 0x10, 0x03, 0x0E, 0x09, 0x00});
  lcdCmdData(0xE1, {0x00, 0x0E, 0x14, 0x03, 0x11, 0x07, 0x31, 0xC1, 0x48, 0x08, 0x0F, 0x0C, 0x31, 0x36, 0x0F});
  lcdCmd(0x11);                                  // yuxudan çıx
  delay(120);
#if LCD_INVERT
  lcdCmd(0x21);                                  // IPS: inversiya açıq
#else
  lcdCmd(0x20);
#endif
  lcdCmd(0x29);                                  // ekranı aç
  delay(20);

  lcdFillRect(0, 0, LCD_W, LCD_H, 0x0000);
  lcdSetBacklight(true);
}

void lcdPushArea(int x0, int y0, int x1, int y1, const uint8_t* px) {
  lcdWindow(x0, y0, x1, y1);
  size_t total = (size_t)(x1 - x0 + 1) * (y1 - y0 + 1) * 2;
  gpio_set_level((gpio_num_t)PIN_LCD_DC, 1);
  while (total) {
    const size_t n = total > LCD_MAX_XFER ? LCD_MAX_XFER : total;
    spi_transaction_t t;
    memset(&t, 0, sizeof(t));
    t.length = n * 8;
    t.tx_buffer = px;
    spi_device_transmit(s_spi, &t);
    px += n;
    total -= n;
  }
}

void lcdFillRect(int x, int y, int w, int h, uint16_t c) {
  if (w <= 0 || h <= 0) return;
  for (int i = 0; i < w; i++) {
    s_lineBuf[i * 2] = c >> 8;
    s_lineBuf[i * 2 + 1] = c & 0xFF;
  }
  lcdWindow(x, y, x + w - 1, y + h - 1);
  gpio_set_level((gpio_num_t)PIN_LCD_DC, 1);
  for (int r = 0; r < h; r++) {
    spi_transaction_t t;
    memset(&t, 0, sizeof(t));
    t.length = (size_t)w * 16;
    t.tx_buffer = s_lineBuf;
    spi_device_transmit(s_spi, &t);
  }
}

void lcdColorTest() {
  const int w = LCD_W / 3;
  lcdFillRect(0, 0, w, LCD_H, 0xF800);           // qırmızı
  lcdFillRect(w, 0, w, LCD_H, 0x07E0);           // yaşıl
  lcdFillRect(2 * w, 0, LCD_W - 2 * w, LCD_H, 0x001F);  // mavi
}

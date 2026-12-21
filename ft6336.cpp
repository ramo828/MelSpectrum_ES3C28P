// ============================================================================
//  ft6336.cpp
// ============================================================================
#include "ft6336.h"
#include "app_config.h"

static TwoWire* s_w = nullptr;

bool ftBegin(TwoWire& wire) {
  s_w = &wire;
  pinMode(PIN_TP_RST, OUTPUT);
  pinMode(PIN_TP_INT, INPUT_PULLUP);
  digitalWrite(PIN_TP_RST, LOW);
  delay(10);
  digitalWrite(PIN_TP_RST, HIGH);
  delay(300);                                       // FT6336 açılış vaxtı
  s_w->beginTransmission(FT6336_ADDR);
  return s_w->endTransmission() == 0;
}

bool ftRead(uint16_t& rawX, uint16_t& rawY) {
  if (!s_w) return false;
  s_w->beginTransmission(FT6336_ADDR);
  s_w->write((uint8_t)0x02);                        // TD_STATUS
  if (s_w->endTransmission(true) != 0) return false;
  if (s_w->requestFrom((int)FT6336_ADDR, 5) != 5) return false;
  uint8_t b[5];
  for (int i = 0; i < 5; i++) b[i] = s_w->read();
  const uint8_t touches = b[0] & 0x0F;
  if (touches == 0 || touches > 2) return false;
  rawX = ((b[1] & 0x0F) << 8) | b[2];
  rawY = ((b[3] & 0x0F) << 8) | b[4];
  return true;
}

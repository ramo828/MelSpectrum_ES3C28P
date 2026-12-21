// ============================================================================
//  ui_types.h - .ino-dakı funksiya parametrlərində istifadə olunan tiplər.
//  (Arduino-nun avtomatik prototip yaradıcısı .ino daxilindəki struct-ları görmür,
//   ona görə burada təyin olunur.)
// ============================================================================
#pragma once
#include <stdint.h>

struct CP {            // rəng xəritəsi nəzarət nöqtəsi: t = 0..1, RGB
  float t;
  uint8_t r, g, b;
};

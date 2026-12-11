// Status screen on I2C1 (PB8 = SCL / D15, PB9 = SDA / D14).
// Finds the display by itself at start-up:
//   0x3C / 0x3D            -> SSD1306 (or SH1106) 128x64 OLED
//   0x20-0x27 / 0x38-0x3F  -> 16x2 HD44780 LCD with a PCF8574 I2C backpack
// Shows "Calibrating" while a stick is calibrating, "Volume N" (1-100) for a moment
// after the volume knob moves, and "Keep Playing" the rest of the time.
#ifndef SCREEN_H
#define SCREEN_H

#include <stdint.h>
#include <stdbool.h>
#include "main.h"

typedef enum {
  SCREEN_NONE = 0,   // nothing answered on I2C1
  SCREEN_OLED,
  SCREEN_LCD,
} screen_kind_t;

typedef enum {
  VIEW_KEEP_PLAYING = 0,
  VIEW_CALIBRATING,
  VIEW_VOLUME,
} screen_view_t;

// What to show, worked out from the inputs below (no I2C, so it can be tested on a PC)
typedef struct {
  bool     have_ref;    // vol_ref has been set from the first reading
  float    filt;        // smoothed ADC reading
  int      vol_ref;     // percent the last "knob moved" decision was based on
  int      vol_shown;   // percent on screen
  uint32_t vol_until;   // show the volume until this time (ms)
} screen_logic_t;

#define SCREEN_VOL_STEP     2      // knob must move this many percent to count as "being changed"
#define SCREEN_VOL_HOLD_MS  1500U  // keep showing the volume this long after the last change

// adc_raw: 12-bit reading from the volume knob. Returns the view, and the percent in *pct.
screen_view_t screen_pick(screen_logic_t *s, uint32_t now_ms, bool calibrating,
                          uint16_t adc_raw, int *pct);

// ADC 0..4095 -> 1..100
int screen_adc_to_pct(float adc);

// Probe I2C1 and set the display up. Returns what it found.
screen_kind_t screen_init(I2C_HandleTypeDef *hi2c);

// List every 7-bit address that answers on the bus (for the debug print). Returns the count.
int screen_scan(I2C_HandleTypeDef *hi2c, uint8_t *found, int max);

// Draw a view. Returns false if the display stopped answering (call screen_init again).
bool screen_draw(screen_view_t view, int pct);

#endif

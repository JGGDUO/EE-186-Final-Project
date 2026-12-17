// Status screen driver: SSD1306/SH1106 OLED or 16x2 LCD (PCF8574 backpack) on I2C1.
// See screen.h. Called only from screen_task, so no locking is needed here.
#include "screen.h"
#include "cmsis_os.h"
#include <string.h>

// Small int -> text (0..999), appended to dst. snprintf is avoided: screen_task has a 1 KB stack.
static void put_int(char *dst, int v)
{
  char tmp[4];
  int n = 0;
  if (v < 0) v = 0;
  if (v > 999) v = 999;
  do { tmp[n++] = (char)('0' + v % 10); v /= 10; } while (v && n < 3);
  dst += strlen(dst);
  while (n) *dst++ = tmp[--n];
  *dst = 0;
}

// ---- settings -----------------------------------------------------------------
#define OLED_WIDTH       128
#define OLED_HEIGHT      64    // 32 for a 128x32 OLED
#define OLED_COL_OFFSET  0     // 0 for SSD1306; set to 2 if it's an SH1106 (picture shifted / edge junk)
#define I2C_TIMEOUT_MS   20

// ---- state --------------------------------------------------------------------
static I2C_HandleTypeDef *s_i2c;
static screen_kind_t s_kind = SCREEN_NONE;
static uint16_t s_addr;                         // 8-bit HAL address (7-bit << 1)
static uint8_t s_fb[OLED_WIDTH * OLED_HEIGHT / 8]; // OLED frame buffer, 1 bit per pixel, 8 rows per byte

// ---- 5x7 font, ASCII 0x20..0x7E, 5 columns per glyph, bit 0 = top row -------------
static const uint8_t font5x7[95][5] = {
  {0x00,0x00,0x00,0x00,0x00},{0x00,0x00,0x5F,0x00,0x00},{0x00,0x07,0x00,0x07,0x00},{0x14,0x7F,0x14,0x7F,0x14},
  {0x24,0x2A,0x7F,0x2A,0x12},{0x23,0x13,0x08,0x64,0x62},{0x36,0x49,0x55,0x22,0x50},{0x00,0x05,0x03,0x00,0x00},
  {0x00,0x1C,0x22,0x41,0x00},{0x00,0x41,0x22,0x1C,0x00},{0x08,0x2A,0x1C,0x2A,0x08},{0x08,0x08,0x3E,0x08,0x08},
  {0x00,0x50,0x30,0x00,0x00},{0x08,0x08,0x08,0x08,0x08},{0x00,0x60,0x60,0x00,0x00},{0x20,0x10,0x08,0x04,0x02},
  {0x3E,0x51,0x49,0x45,0x3E},{0x00,0x42,0x7F,0x40,0x00},{0x42,0x61,0x51,0x49,0x46},{0x21,0x41,0x45,0x4B,0x31},
  {0x18,0x14,0x12,0x7F,0x10},{0x27,0x45,0x45,0x45,0x39},{0x3C,0x4A,0x49,0x49,0x30},{0x01,0x71,0x09,0x05,0x03},
  {0x36,0x49,0x49,0x49,0x36},{0x06,0x49,0x49,0x29,0x1E},{0x00,0x36,0x36,0x00,0x00},{0x00,0x56,0x36,0x00,0x00},
  {0x08,0x14,0x22,0x41,0x00},{0x14,0x14,0x14,0x14,0x14},{0x00,0x41,0x22,0x14,0x08},{0x02,0x01,0x51,0x09,0x06},
  {0x32,0x49,0x79,0x41,0x3E},{0x7E,0x11,0x11,0x11,0x7E},{0x7F,0x49,0x49,0x49,0x36},{0x3E,0x41,0x41,0x41,0x22},
  {0x7F,0x41,0x41,0x22,0x1C},{0x7F,0x49,0x49,0x49,0x41},{0x7F,0x09,0x09,0x09,0x01},{0x3E,0x41,0x49,0x49,0x7A},
  {0x7F,0x08,0x08,0x08,0x7F},{0x00,0x41,0x7F,0x41,0x00},{0x20,0x40,0x41,0x3F,0x01},{0x7F,0x08,0x14,0x22,0x41},
  {0x7F,0x40,0x40,0x40,0x40},{0x7F,0x02,0x0C,0x02,0x7F},{0x7F,0x04,0x08,0x10,0x7F},{0x3E,0x41,0x41,0x41,0x3E},
  {0x7F,0x09,0x09,0x09,0x06},{0x3E,0x41,0x51,0x21,0x5E},{0x7F,0x09,0x19,0x29,0x46},{0x46,0x49,0x49,0x49,0x31},
  {0x01,0x01,0x7F,0x01,0x01},{0x3F,0x40,0x40,0x40,0x3F},{0x1F,0x20,0x40,0x20,0x1F},{0x3F,0x40,0x38,0x40,0x3F},
  {0x63,0x14,0x08,0x14,0x63},{0x07,0x08,0x70,0x08,0x07},{0x61,0x51,0x49,0x45,0x43},{0x00,0x7F,0x41,0x41,0x00},
  {0x02,0x04,0x08,0x10,0x20},{0x00,0x41,0x41,0x7F,0x00},{0x04,0x02,0x01,0x02,0x04},{0x40,0x40,0x40,0x40,0x40},
  {0x00,0x01,0x02,0x04,0x00},{0x20,0x54,0x54,0x54,0x78},{0x7F,0x48,0x44,0x44,0x38},{0x38,0x44,0x44,0x44,0x20},
  {0x38,0x44,0x44,0x48,0x7F},{0x38,0x54,0x54,0x54,0x18},{0x08,0x7E,0x09,0x01,0x02},{0x0C,0x52,0x52,0x52,0x3E},
  {0x7F,0x08,0x04,0x04,0x78},{0x00,0x44,0x7D,0x40,0x00},{0x20,0x40,0x44,0x3D,0x00},{0x7F,0x10,0x28,0x44,0x00},
  {0x00,0x41,0x7F,0x40,0x00},{0x7C,0x04,0x18,0x04,0x78},{0x7C,0x08,0x04,0x04,0x78},{0x38,0x44,0x44,0x44,0x38},
  {0x7C,0x14,0x14,0x14,0x08},{0x08,0x14,0x14,0x18,0x7C},{0x7C,0x08,0x04,0x04,0x08},{0x48,0x54,0x54,0x54,0x20},
  {0x04,0x3F,0x44,0x40,0x20},{0x3C,0x40,0x40,0x20,0x7C},{0x1C,0x20,0x40,0x20,0x1C},{0x3C,0x40,0x30,0x40,0x3C},
  {0x44,0x28,0x10,0x28,0x44},{0x0C,0x50,0x50,0x50,0x3C},{0x44,0x64,0x54,0x4C,0x44},{0x00,0x08,0x36,0x41,0x00},
  {0x00,0x00,0x7F,0x00,0x00},{0x00,0x41,0x36,0x08,0x00},{0x08,0x04,0x08,0x10,0x08},
};

// ================================================================================
// Logic (pure, testable on a PC)
// ================================================================================
int screen_adc_to_pct(float adc)
{
  if (adc < 0.0f) adc = 0.0f;
  if (adc > 4095.0f) adc = 4095.0f;
  return 1 + (int)(adc * 99.0f / 4095.0f + 0.5f);   // 0 -> 1, 4095 -> 100
}

screen_view_t screen_pick(screen_logic_t *s, uint32_t now_ms, bool calibrating,
                          uint16_t adc_raw, int *pct)
{
  // Light smoothing so ADC noise can't look like the knob turning; snaps once close
  if (!s->have_ref) {
    s->filt = adc_raw;
    s->vol_ref = s->vol_shown = screen_adc_to_pct(s->filt);
    s->vol_until = now_ms;            // no volume screen at power-up
    s->have_ref = true;
  } else {
    float d = (float)adc_raw - s->filt;
    s->filt = (d > -4.0f && d < 4.0f) ? (float)adc_raw : s->filt + 0.4f * d;
  }
  float pf = 1.0f + s->filt * 99.0f / 4095.0f;            // percent, not rounded
  float off = pf - (float)s->vol_shown;
  if (off < 0.0f) off = -off;

  // From "Keep Playing" the knob must move SCREEN_VOL_STEP % to bring the volume up.
  // While it's up, the number changes only when the reading is a full 1 % away from it,
  // so noise on a 73/74 boundary can't flicker the number or keep the screen up; every
  // change restarts the hold time.
  bool showing = (int32_t)(s->vol_until - now_ms) > 0;
  if (off >= (showing ? 1.0f : (float)SCREEN_VOL_STEP)) {
    s->vol_shown = screen_adc_to_pct(s->filt);
    s->vol_until = now_ms + SCREEN_VOL_HOLD_MS;
    showing = true;
  }
  s->vol_ref = s->vol_shown;
  *pct = s->vol_shown;

  if (calibrating) return VIEW_CALIBRATING;
  if (showing) return VIEW_VOLUME;
  return VIEW_KEEP_PLAYING;
}

// ================================================================================
// OLED frame buffer drawing
// ================================================================================
static int glyph_index(char c) { return (c < 0x20 || c > 0x7E) ? 0 : c - 0x20; }

// First and last non-empty column, so letters are spaced by their real width.
// Digits keep all 5 columns so numbers don't jump around while they change.
static void glyph_span(char c, int *first, int *last)
{
  const uint8_t *g = font5x7[glyph_index(c)];
  if (c == ' ') { *first = 0; *last = 1; return; }       // 2 columns + gap = 3 wide
  if (c >= '0' && c <= '9') { *first = 0; *last = 4; return; }
  int f = 0, l = 4;
  while (f < 4 && g[f] == 0) f++;
  while (l > f && g[l] == 0) l--;
  *first = f; *last = l;
}

static void fb_pixel(int x, int y)
{
  if (x < 0 || x >= OLED_WIDTH || y < 0 || y >= OLED_HEIGHT) return;
  s_fb[(y >> 3) * OLED_WIDTH + x] |= (uint8_t)(1u << (y & 7));
}

static int text_width(const char *t, int scale)
{
  int w = 0;
  for (; *t; t++) {
    int f, l;
    glyph_span(*t, &f, &l);
    w += (l - f + 1) + (t[1] ? 1 : 0);   // glyph + 1 column gap
  }
  return w * scale;
}

// Draw text with its top at y, centred horizontally, each font pixel scale x scale
static void fb_text_centered(const char *t, int y, int scale)
{
  int x = (OLED_WIDTH - text_width(t, scale)) / 2;
  for (; *t; t++) {
    const uint8_t *g = font5x7[glyph_index(*t)];
    int f, l;
    glyph_span(*t, &f, &l);
    for (int col = f; col <= l; col++, x += scale)
      for (int row = 0; row < 7; row++)
        if (g[col] & (1u << row))
          for (int dx = 0; dx < scale; dx++)
            for (int dy = 0; dy < scale; dy++)
              fb_pixel(x + dx, y + row * scale + dy);
    x += scale;   // gap
  }
}

static void fb_bar(int y, int h, int pct)
{
  int w = (OLED_WIDTH - 4) * pct / 100;
  for (int x = 0; x < OLED_WIDTH; x++) {          // outline
    fb_pixel(x, y); fb_pixel(x, y + h - 1);
  }
  for (int yy = y; yy < y + h; yy++) { fb_pixel(0, yy); fb_pixel(OLED_WIDTH - 1, yy); }
  for (int yy = y + 2; yy < y + h - 2; yy++)      // fill
    for (int x = 2; x < 2 + w; x++) fb_pixel(x, yy);
}

static void fb_render(screen_view_t view, int pct)
{
  char num[16] = "";
  memset(s_fb, 0, sizeof(s_fb));
#if OLED_HEIGHT >= 64
  switch (view) {
  case VIEW_CALIBRATING:
    fb_text_centered("Calibrating", 14, 2);
    fb_text_centered("keep sticks still", 40, 1);
    break;
  case VIEW_VOLUME:
    put_int(num, pct);
    fb_text_centered("Volume", 0, 2);
    fb_text_centered(num, 18, 4);
    fb_bar(54, 10, pct);
    break;
  default:
    fb_text_centered("Keep", 6, 3);
    fb_text_centered("Playing", 36, 3);
    break;
  }
#else
  switch (view) {
  case VIEW_CALIBRATING:
    fb_text_centered("Calibrating", 2, 2);
    fb_text_centered("keep sticks still", 22, 1);
    break;
  case VIEW_VOLUME:
    strcpy(num, "Volume ");
    put_int(num, pct);
    fb_text_centered(num, 2, 2);
    fb_bar(22, 10, pct);
    break;
  default:
    fb_text_centered("Keep Playing", 9, 2);
    break;
  }
#endif
}

// Exposed for the PC test only
const uint8_t *screen_test_render(screen_view_t view, int pct, int *w, int *h)
{
  fb_render(view, pct);
  *w = OLED_WIDTH; *h = OLED_HEIGHT;
  return s_fb;
}

// ================================================================================
// OLED over I2C (works for SSD1306 and SH1106: page addressing, column set per page)
// ================================================================================
static bool i2c_tx(const uint8_t *d, uint16_t n)
{
  return HAL_I2C_Master_Transmit(s_i2c, s_addr, (uint8_t *)d, n, I2C_TIMEOUT_MS) == HAL_OK;
}

static bool oled_init(void)
{
  static const uint8_t init[] = {
    0x00,                     // control byte: commands follow
    0xAE,                     // display off
    0xD5, 0x80,               // clock divide
    0xA8, OLED_HEIGHT - 1,    // multiplex ratio
    0xD3, 0x00,               // display offset
    0x40,                     // start line 0
    0x8D, 0x14,               // charge pump on (SSD1306)
    0x20, 0x02,               // page addressing mode
    0xA1,                     // segment remap (column 127 = SEG0)
    0xC8,                     // COM scan direction: remapped
    0xDA, (OLED_HEIGHT == 64) ? 0x12 : 0x02,   // COM pins
    0x81, 0xCF,               // contrast
    0xD9, 0xF1,               // pre-charge
    0xDB, 0x40,               // VCOMH
    0x2E,                     // scrolling off
    0xA4,                     // show RAM
    0xA6,                     // not inverted
    0xAF,                     // display on
  };
  return i2c_tx(init, sizeof(init));
}

static bool oled_flush(void)
{
  uint8_t buf[1 + OLED_WIDTH];
  for (int page = 0; page < OLED_HEIGHT / 8; page++) {
    const uint8_t cmd[] = { 0x00, (uint8_t)(0xB0 + page),
                            (uint8_t)(OLED_COL_OFFSET & 0x0F), (uint8_t)(0x10 | (OLED_COL_OFFSET >> 4)) };
    if (!i2c_tx(cmd, sizeof(cmd))) return false;
    buf[0] = 0x40;            // control byte: data follows
    memcpy(&buf[1], &s_fb[page * OLED_WIDTH], OLED_WIDTH);
    if (!i2c_tx(buf, sizeof(buf))) return false;
  }
  return true;
}

// ================================================================================
// 16x2 LCD through a PCF8574 backpack (P0 RS, P1 RW, P2 EN, P3 backlight, P4-P7 D4-D7)
// ================================================================================
#define LCD_RS  0x01
#define LCD_EN  0x04
#define LCD_BL  0x08

static bool lcd_nibble(uint8_t hi4, uint8_t flags)
{
  uint8_t v = (uint8_t)((hi4 & 0xF0) | flags | LCD_BL);
  uint8_t seq[2] = { (uint8_t)(v | LCD_EN), v };   // EN pulse; the I2C byte time covers the timing
  return i2c_tx(seq, 2);
}

static bool lcd_byte(uint8_t b, uint8_t flags)
{
  uint8_t hi = (uint8_t)((b & 0xF0) | flags | LCD_BL), lo = (uint8_t)((b << 4) | flags | LCD_BL);
  uint8_t seq[4] = { (uint8_t)(hi | LCD_EN), hi, (uint8_t)(lo | LCD_EN), lo };
  return i2c_tx(seq, 4);
}

static bool lcd_init(void)
{
  osDelay(50);                                    // LCD power-up
  bool ok = lcd_nibble(0x30, 0); osDelay(5);      // reset sequence into 4-bit mode
  ok = ok && lcd_nibble(0x30, 0); osDelay(1);
  ok = ok && lcd_nibble(0x30, 0); osDelay(1);
  ok = ok && lcd_nibble(0x20, 0); osDelay(1);
  ok = ok && lcd_byte(0x28, 0);                   // 4-bit, 2 lines, 5x8
  ok = ok && lcd_byte(0x08, 0);                   // display off
  ok = ok && lcd_byte(0x01, 0); osDelay(2);       // clear
  ok = ok && lcd_byte(0x06, 0);                   // cursor moves right
  ok = ok && lcd_byte(0x0C, 0);                   // display on, no cursor
  return ok;
}

// Write a whole line, centred and padded to 16 so nothing old is left behind
static bool lcd_line(int row, const char *t)
{
  char line[17];
  int n = (int)strlen(t);
  if (n > 16) n = 16;
  int pad = (16 - n) / 2;
  memset(line, ' ', 16);
  memcpy(&line[pad], t, (size_t)n);
  line[16] = 0;
  bool ok = lcd_byte((uint8_t)(0x80 | (row ? 0x40 : 0x00)), 0);
  for (int i = 0; i < 16 && ok; i++) ok = lcd_byte((uint8_t)line[i], LCD_RS);
  return ok;
}

// ================================================================================
// Public
// ================================================================================
int screen_scan(I2C_HandleTypeDef *hi2c, uint8_t *found, int max)
{
  int n = 0;
  for (uint8_t a = 0x08; a <= 0x77 && n < max; a++)
    if (HAL_I2C_IsDeviceReady(hi2c, (uint16_t)(a << 1), 1, 2) == HAL_OK)
      found[n++] = a;
  return n;
}

screen_kind_t screen_init(I2C_HandleTypeDef *hi2c)
{
  static const uint8_t oled_addrs[] = { 0x3C, 0x3D };
  static const uint8_t lcd_addrs[]  = { 0x27, 0x3F, 0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26,
                                        0x38, 0x39, 0x3A, 0x3B, 0x3E };
  s_i2c = hi2c;
  s_kind = SCREEN_NONE;
  for (unsigned i = 0; i < sizeof(oled_addrs); i++)
    if (HAL_I2C_IsDeviceReady(hi2c, (uint16_t)(oled_addrs[i] << 1), 2, 5) == HAL_OK) {
      s_addr = (uint16_t)(oled_addrs[i] << 1);
      if (oled_init()) s_kind = SCREEN_OLED;
      return s_kind;
    }
  for (unsigned i = 0; i < sizeof(lcd_addrs); i++)
    if (HAL_I2C_IsDeviceReady(hi2c, (uint16_t)(lcd_addrs[i] << 1), 2, 5) == HAL_OK) {
      s_addr = (uint16_t)(lcd_addrs[i] << 1);
      if (lcd_init()) s_kind = SCREEN_LCD;
      return s_kind;
    }
  return s_kind;
}

bool screen_draw(screen_view_t view, int pct)
{
  char num[17] = "";
  switch (s_kind) {
  case SCREEN_OLED:
    fb_render(view, pct);
    return oled_flush();
  case SCREEN_LCD:
    switch (view) {
    case VIEW_CALIBRATING:
      return lcd_line(0, "Calibrating") && lcd_line(1, "keep still");
    case VIEW_VOLUME:
      put_int(num, pct);
      return lcd_line(0, "Volume") && lcd_line(1, num);
    default:
      return lcd_line(0, "Keep Playing") && lcd_line(1, "");
    }
  default:
    return false;
  }
}

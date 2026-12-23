/**
 * @file oled_ssd1315.c
 * @brief Lightweight 128x64 I2C OLED driver for HS96L03W2C03 (SSD1315 / SSD1306 compatible).
 */

#include "oled_ssd1315.h"

#include <string.h>

#define OLED_ADDR_PRIMARY (0x3CU << 1)
#define OLED_ADDR_FALLBACK (0x3DU << 1)
#define OLED_I2C_TIMEOUT_MS 20U

static I2C_HandleTypeDef *s_hi2c = NULL;
static uint16_t s_dev_addr = OLED_ADDR_PRIMARY;
static bool s_ready = false;
static uint8_t s_fb[OLED_PAGES][OLED_WIDTH];

/* Standard 5x7 ASCII bitmap font (0x20 ' ' through 0x7E '~'), column-major, LSB = top pixel. */
static const uint8_t kFont5x7[95][5] = {
    {0x00, 0x00, 0x00, 0x00, 0x00}, /* ' ' */
    {0x00, 0x00, 0x5F, 0x00, 0x00}, /* '!' */
    {0x00, 0x07, 0x00, 0x07, 0x00}, /* '"' */
    {0x14, 0x7F, 0x14, 0x7F, 0x14}, /* '#' */
    {0x24, 0x2A, 0x7F, 0x2A, 0x12}, /* '$' */
    {0x23, 0x13, 0x08, 0x64, 0x62}, /* '%' */
    {0x36, 0x49, 0x55, 0x22, 0x50}, /* '&' */
    {0x00, 0x05, 0x03, 0x00, 0x00}, /* ''' */
    {0x00, 0x1C, 0x22, 0x41, 0x00}, /* '(' */
    {0x00, 0x41, 0x22, 0x1C, 0x00}, /* ')' */
    {0x14, 0x08, 0x3E, 0x08, 0x14}, /* '*' */
    {0x08, 0x08, 0x3E, 0x08, 0x08}, /* '+' */
    {0x00, 0x50, 0x30, 0x00, 0x00}, /* ',' */
    {0x08, 0x08, 0x08, 0x08, 0x08}, /* '-' */
    {0x00, 0x60, 0x60, 0x00, 0x00}, /* '.' */
    {0x20, 0x10, 0x08, 0x04, 0x02}, /* '/' */
    {0x3E, 0x51, 0x49, 0x45, 0x3E}, /* '0' */
    {0x00, 0x42, 0x7F, 0x40, 0x00}, /* '1' */
    {0x42, 0x61, 0x51, 0x49, 0x46}, /* '2' */
    {0x21, 0x41, 0x45, 0x4B, 0x31}, /* '3' */
    {0x18, 0x14, 0x12, 0x7F, 0x10}, /* '4' */
    {0x27, 0x45, 0x45, 0x45, 0x39}, /* '5' */
    {0x3C, 0x4A, 0x49, 0x49, 0x30}, /* '6' */
    {0x01, 0x71, 0x09, 0x05, 0x03}, /* '7' */
    {0x36, 0x49, 0x49, 0x49, 0x36}, /* '8' */
    {0x06, 0x49, 0x49, 0x29, 0x1E}, /* '9' */
    {0x00, 0x36, 0x36, 0x00, 0x00}, /* ':' */
    {0x00, 0x56, 0x36, 0x00, 0x00}, /* ';' */
    {0x08, 0x14, 0x22, 0x41, 0x00}, /* '<' */
    {0x14, 0x14, 0x14, 0x14, 0x14}, /* '=' */
    {0x00, 0x41, 0x22, 0x14, 0x08}, /* '>' */
    {0x02, 0x01, 0x51, 0x09, 0x06}, /* '?' */
    {0x32, 0x49, 0x79, 0x41, 0x3E}, /* '@' */
    {0x7E, 0x11, 0x11, 0x11, 0x7E}, /* 'A' */
    {0x7F, 0x49, 0x49, 0x49, 0x36}, /* 'B' */
    {0x3E, 0x41, 0x41, 0x41, 0x22}, /* 'C' */
    {0x7F, 0x41, 0x41, 0x22, 0x1C}, /* 'D' */
    {0x7F, 0x49, 0x49, 0x49, 0x41}, /* 'E' */
    {0x7F, 0x09, 0x09, 0x09, 0x01}, /* 'F' */
    {0x3E, 0x41, 0x49, 0x49, 0x7A}, /* 'G' */
    {0x7F, 0x08, 0x08, 0x08, 0x7F}, /* 'H' */
    {0x00, 0x41, 0x7F, 0x41, 0x00}, /* 'I' */
    {0x20, 0x40, 0x41, 0x3F, 0x01}, /* 'J' */
    {0x7F, 0x08, 0x14, 0x22, 0x41}, /* 'K' */
    {0x7F, 0x40, 0x40, 0x40, 0x40}, /* 'L' */
    {0x7F, 0x02, 0x0C, 0x02, 0x7F}, /* 'M' */
    {0x7F, 0x04, 0x08, 0x10, 0x7F}, /* 'N' */
    {0x3E, 0x41, 0x41, 0x41, 0x3E}, /* 'O' */
    {0x7F, 0x09, 0x09, 0x09, 0x06}, /* 'P' */
    {0x3E, 0x41, 0x51, 0x21, 0x5E}, /* 'Q' */
    {0x7F, 0x09, 0x19, 0x29, 0x46}, /* 'R' */
    {0x46, 0x49, 0x49, 0x49, 0x31}, /* 'S' */
    {0x01, 0x01, 0x7F, 0x01, 0x01}, /* 'T' */
    {0x3F, 0x40, 0x40, 0x40, 0x3F}, /* 'U' */
    {0x1F, 0x20, 0x40, 0x20, 0x1F}, /* 'V' */
    {0x3F, 0x40, 0x38, 0x40, 0x3F}, /* 'W' */
    {0x63, 0x14, 0x08, 0x14, 0x63}, /* 'X' */
    {0x07, 0x08, 0x70, 0x08, 0x07}, /* 'Y' */
    {0x61, 0x51, 0x49, 0x45, 0x43}, /* 'Z' */
    {0x00, 0x7F, 0x41, 0x41, 0x00}, /* '[' */
    {0x02, 0x04, 0x08, 0x10, 0x20}, /* '\' */
    {0x00, 0x41, 0x41, 0x7F, 0x00}, /* ']' */
    {0x04, 0x02, 0x01, 0x02, 0x04}, /* '^' */
    {0x40, 0x40, 0x40, 0x40, 0x40}, /* '_' */
    {0x00, 0x01, 0x02, 0x04, 0x00}, /* '`' */
    {0x20, 0x54, 0x54, 0x54, 0x78}, /* 'a' */
    {0x7F, 0x48, 0x44, 0x44, 0x38}, /* 'b' */
    {0x38, 0x44, 0x44, 0x44, 0x20}, /* 'c' */
    {0x38, 0x44, 0x44, 0x48, 0x7F}, /* 'd' */
    {0x38, 0x54, 0x54, 0x54, 0x18}, /* 'e' */
    {0x08, 0x7E, 0x09, 0x01, 0x02}, /* 'f' */
    {0x0C, 0x52, 0x52, 0x52, 0x3E}, /* 'g' */
    {0x7F, 0x08, 0x04, 0x04, 0x78}, /* 'h' */
    {0x00, 0x44, 0x7D, 0x40, 0x00}, /* 'i' */
    {0x20, 0x40, 0x44, 0x3D, 0x00}, /* 'j' */
    {0x7F, 0x10, 0x28, 0x44, 0x00}, /* 'k' */
    {0x00, 0x41, 0x7F, 0x40, 0x00}, /* 'l' */
    {0x7C, 0x04, 0x18, 0x04, 0x78}, /* 'm' */
    {0x7C, 0x08, 0x04, 0x04, 0x78}, /* 'n' */
    {0x38, 0x44, 0x44, 0x44, 0x38}, /* 'o' */
    {0x7C, 0x14, 0x14, 0x14, 0x08}, /* 'p' */
    {0x08, 0x14, 0x14, 0x18, 0x7C}, /* 'q' */
    {0x7C, 0x08, 0x04, 0x04, 0x08}, /* 'r' */
    {0x48, 0x54, 0x54, 0x54, 0x20}, /* 's' */
    {0x04, 0x3F, 0x44, 0x40, 0x20}, /* 't' */
    {0x3C, 0x40, 0x40, 0x20, 0x7C}, /* 'u' */
    {0x1C, 0x20, 0x40, 0x20, 0x1C}, /* 'v' */
    {0x3C, 0x40, 0x30, 0x40, 0x3C}, /* 'w' */
    {0x44, 0x28, 0x10, 0x28, 0x44}, /* 'x' */
    {0x0C, 0x50, 0x50, 0x50, 0x3C}, /* 'y' */
    {0x44, 0x64, 0x54, 0x4C, 0x44}, /* 'z' */
    {0x00, 0x08, 0x36, 0x41, 0x00}, /* '{' */
    {0x00, 0x00, 0x7F, 0x00, 0x00}, /* '|' */
    {0x00, 0x41, 0x36, 0x08, 0x00}, /* '}' */
    {0x10, 0x08, 0x08, 0x10, 0x08}, /* '~' */
};

static bool oled_write_cmds(const uint8_t *cmds, uint16_t len) {
    if (s_hi2c == NULL) {
        return false;
    }
    return HAL_I2C_Mem_Write(s_hi2c, s_dev_addr, 0x00U, I2C_MEMADD_SIZE_8BIT, (uint8_t *)cmds, len,
                             OLED_I2C_TIMEOUT_MS) == HAL_OK;
}

bool OLED_Init(I2C_HandleTypeDef *hi2c) {
    s_hi2c = hi2c;
    s_ready = false;

    if (s_hi2c == NULL) {
        return false;
    }

    HAL_Delay(20U);

    if (HAL_I2C_IsDeviceReady(s_hi2c, OLED_ADDR_PRIMARY, 2U, OLED_I2C_TIMEOUT_MS) == HAL_OK) {
        s_dev_addr = OLED_ADDR_PRIMARY;
    } else if (HAL_I2C_IsDeviceReady(s_hi2c, OLED_ADDR_FALLBACK, 2U, OLED_I2C_TIMEOUT_MS) ==
               HAL_OK) {
        s_dev_addr = OLED_ADDR_FALLBACK;
    } else {
        return false;
    }

    /* Standard SSD1315 / SSD1306 128x64 initialization sequence (Page Addressing Mode). */
    static const uint8_t kInitSeq[] = {
        0xAEU,        /* Display OFF */
        0xD5U, 0x80U, /* Display clock divide ratio / oscillator freq */
        0xA8U, 0x3FU, /* Multiplex ratio: 1/64 */
        0xD3U, 0x00U, /* Display offset: 0 */
        0x40U,        /* Start line: 0 */
        0x8DU, 0x14U, /* Enable internal charge pump */
        0x20U, 0x02U, /* Memory addressing mode: Page Addressing */
        0xA1U,        /* Segment remap: col 127 mapped to SEG0 */
        0xC8U,        /* COM output scan direction: remapped */
        0xDAU, 0x12U, /* COM pins hardware configuration: alternative */
        0x81U, 0xCFU, /* Contrast control */
        0xD9U, 0xF1U, /* Pre-charge period */
        0xDBU, 0x30U, /* VCOMH deselect level (0.83*VCC, safe for SSD1315) */
        0xA4U,        /* Entire display follows RAM */
        0xA6U,        /* Normal display (not inverted) */
        0x2EU,        /* Deactivate scroll */
        0xAFU,        /* Display ON */
    };

    if (!oled_write_cmds(kInitSeq, (uint16_t)sizeof(kInitSeq))) {
        return false;
    }

    s_ready = true;
    OLED_Clear();
    OLED_Flush();
    return true;
}

bool OLED_IsReady(void) { return s_ready; }

void OLED_Clear(void) { memset(s_fb, 0, sizeof(s_fb)); }

bool OLED_Flush(void) {
    if (!s_ready || s_hi2c == NULL) {
        return false;
    }

    for (uint8_t page = 0; page < OLED_PAGES; ++page) {
        uint8_t page_cmds[3] = {(uint8_t)(0xB0U | page), 0x00U, 0x10U};
        if (!oled_write_cmds(page_cmds, 3U)) {
            return false;
        }
        if (HAL_I2C_Mem_Write(s_hi2c, s_dev_addr, 0x40U, I2C_MEMADD_SIZE_8BIT, s_fb[page],
                              OLED_WIDTH, OLED_I2C_TIMEOUT_MS) != HAL_OK) {
            return false;
        }
    }
    return true;
}

void OLED_SetContrast(uint8_t contrast) {
    if (!s_ready) {
        return;
    }
    uint8_t cmds[2] = {0x81U, contrast};
    (void)oled_write_cmds(cmds, 2U);
}

void OLED_DrawPixel(int16_t x, int16_t y, bool on) {
    if (x < 0 || x >= (int16_t)OLED_WIDTH || y < 0 || y >= (int16_t)OLED_HEIGHT) {
        return;
    }
    uint8_t page = (uint8_t)(y >> 3);
    uint8_t bit = (uint8_t)(1U << (y & 7));
    if (on) {
        s_fb[page][x] |= bit;
    } else {
        s_fb[page][x] &= (uint8_t)(~bit);
    }
}

void OLED_DrawHLine(int16_t x, int16_t y, int16_t len, bool on) {
    for (int16_t i = 0; i < len; ++i) {
        OLED_DrawPixel((int16_t)(x + i), y, on);
    }
}

void OLED_DrawVLine(int16_t x, int16_t y, int16_t len, bool on) {
    for (int16_t i = 0; i < len; ++i) {
        OLED_DrawPixel(x, (int16_t)(y + i), on);
    }
}

void OLED_DrawRect(int16_t x, int16_t y, int16_t w, int16_t h, bool on) {
    if (w <= 0 || h <= 0) {
        return;
    }
    OLED_DrawHLine(x, y, w, on);
    OLED_DrawHLine(x, (int16_t)(y + h - 1), w, on);
    OLED_DrawVLine(x, y, h, on);
    OLED_DrawVLine((int16_t)(x + w - 1), y, h, on);
}

void OLED_FillRect(int16_t x, int16_t y, int16_t w, int16_t h, bool on) {
    if (w <= 0 || h <= 0) {
        return;
    }
    for (int16_t dy = 0; dy < h; ++dy) {
        OLED_DrawHLine(x, (int16_t)(y + dy), w, on);
    }
}

void OLED_DrawChar(int16_t x, int16_t y, char ch, uint8_t scale, bool invert) {
    if (scale == 0U) {
        scale = 1U;
    }
    uint8_t idx = 0U;
    if (ch >= 0x20 && ch <= 0x7E) {
        idx = (uint8_t)(ch - 0x20);
    }

    const uint8_t *glyph = kFont5x7[idx];
    for (uint8_t col = 0U; col < 6U; ++col) {
        uint8_t col_bits = (col < 5U) ? glyph[col] : 0x00U;
        for (uint8_t row = 0U; row < 8U; ++row) {
            bool pixel_on = ((col_bits & (1U << row)) != 0U);
            if (invert) {
                pixel_on = !pixel_on;
            }
            if (scale == 1U) {
                OLED_DrawPixel((int16_t)(x + col), (int16_t)(y + row), pixel_on);
            } else {
                OLED_FillRect((int16_t)(x + col * scale), (int16_t)(y + row * scale), scale, scale,
                              pixel_on);
            }
        }
    }
}

void OLED_DrawString(int16_t x, int16_t y, const char *str, uint8_t scale, bool invert) {
    if (str == NULL) {
        return;
    }
    if (scale == 0U) {
        scale = 1U;
    }
    int16_t cx = x;
    int16_t step = (int16_t)(6U * scale);
    while (*str != '\0') {
        OLED_DrawChar(cx, y, *str, scale, invert);
        cx = (int16_t)(cx + step);
        ++str;
    }
}

void OLED_DrawBar(int16_t x, int16_t y, int16_t w, int16_t h, uint8_t percent,
                  int8_t marker_percent) {
    if (w < 4 || h < 4) {
        return;
    }
    if (percent > 100U) {
        percent = 100U;
    }

    OLED_DrawRect(x, y, w, h, true);
    int16_t inner_w = (int16_t)(w - 4);
    int16_t inner_h = (int16_t)(h - 4);
    int16_t fill_w = (int16_t)(((int32_t)inner_w * percent) / 100);
    if (fill_w > 0) {
        OLED_FillRect((int16_t)(x + 2), (int16_t)(y + 2), fill_w, inner_h, true);
    }

    if (marker_percent >= 0) {
        int8_t mp = (marker_percent > 100) ? 100 : marker_percent;
        int16_t mx = (int16_t)(x + 2 + (((int32_t)inner_w * mp) / 100));
        /* Draw inverted/contrasting vertical tick across the full bar height. */
        for (int16_t dy = -1; dy <= h; ++dy) {
            bool on = (dy < 0 || dy >= h) ? true : (mx > (x + 2 + fill_w));
            OLED_DrawPixel(mx, (int16_t)(y + dy), on);
        }
    }
}

void OLED_DrawBattery(int16_t x, int16_t y, uint8_t percent, bool charging) {
    if (percent > 100U) {
        percent = 100U;
    }
    /* Body 13x7 + 1px positive terminal on the right */
    OLED_DrawRect(x, y, 13, 7, true);
    OLED_DrawVLine((int16_t)(x + 13), (int16_t)(y + 2), 3, true);

    if (charging) {
        /* Compact lightning-like zigzag inside */
        OLED_DrawHLine((int16_t)(x + 3), (int16_t)(y + 3), 7, true);
        OLED_DrawVLine((int16_t)(x + 6), (int16_t)(y + 2), 3, true);
    } else {
        int16_t fill = (int16_t)(((int32_t)9 * percent + 50) / 100);
        if (fill > 0) {
            OLED_FillRect((int16_t)(x + 2), (int16_t)(y + 2), fill, 3, true);
        }
    }
}

/**
 * @file oled_ssd1315.h
 * @brief Lightweight 128x64 I2C OLED driver for HS96L03W2C03 (SSD1315 / SSD1306 compatible).
 */

#ifndef OLED_SSD1315_H
#define OLED_SSD1315_H

#include <stdbool.h>
#include <stdint.h>

#include "stm32f1xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

#define OLED_WIDTH 128U
#define OLED_HEIGHT 64U
#define OLED_PAGES (OLED_HEIGHT / 8U)

/**
 * @brief Initialize SSD1315/SSD1306 display over I2C.
 *        Auto-probes 7-bit address 0x3C and falls back to 0x3D.
 * @param hi2c Pointer to initialized HAL I2C handle (e.g. &hi2c1).
 * @return true if display responded and initialized, false if no OLED detected.
 */
bool OLED_Init(I2C_HandleTypeDef *hi2c);

/**
 * @brief Returns true if an OLED panel was detected at init time.
 */
bool OLED_IsReady(void);

/**
 * @brief Clear framebuffer (all pixels off).
 */
void OLED_Clear(void);

/**
 * @brief Flush the entire 128x64 framebuffer to the OLED panel.
 * @return true on success.
 */
bool OLED_Flush(void);

/**
 * @brief Set display contrast (0..255).
 */
void OLED_SetContrast(uint8_t contrast);

/**
 * @brief Set or clear a single pixel in framebuffer.
 */
void OLED_DrawPixel(int16_t x, int16_t y, bool on);

/**
 * @brief Draw horizontal / vertical line.
 */
void OLED_DrawHLine(int16_t x, int16_t y, int16_t len, bool on);
void OLED_DrawVLine(int16_t x, int16_t y, int16_t len, bool on);

/**
 * @brief Draw rectangle outline or filled rectangle.
 */
void OLED_DrawRect(int16_t x, int16_t y, int16_t w, int16_t h, bool on);
void OLED_FillRect(int16_t x, int16_t y, int16_t w, int16_t h, bool on);

/**
 * @brief Draw a single ASCII character using the built-in 5x7 font.
 * @param scale Integer scale factor (1 = 6x8 cell, 2 = 12x16, 3 = 18x24).
 * @param invert If true, draws black glyph on lit background cell.
 */
void OLED_DrawChar(int16_t x, int16_t y, char ch, uint8_t scale, bool invert);

/**
 * @brief Draw a null-terminated ASCII string.
 */
void OLED_DrawString(int16_t x, int16_t y, const char *str, uint8_t scale, bool invert);

/**
 * @brief Draw a horizontal progress/level bar with an optional threshold marker tick.
 * @param percent Bar fill level 0..100.
 * @param marker_percent Optional vertical tick 0..100, or <0 to omit.
 */
void OLED_DrawBar(int16_t x, int16_t y, int16_t w, int16_t h, uint8_t percent,
                  int8_t marker_percent);

/**
 * @brief Draw a compact 14x7 battery icon at (x, y).
 * @param percent Charge level 0..100.
 * @param charging If true, renders a charging indicator inside the icon.
 */
void OLED_DrawBattery(int16_t x, int16_t y, uint8_t percent, bool charging);

#ifdef __cplusplus
}
#endif

#endif /* OLED_SSD1315_H */

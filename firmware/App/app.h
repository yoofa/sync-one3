/**
 * @file app.h
 * @brief Application entry points for sync-one3 Audio/Video Sync Analyzer.
 */

#ifndef APP_H
#define APP_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Firmware version string reported over UART and boot splash.
 */
#define APP_FW_VERSION "1.0.0"

/**
 * @brief Initialize application modules (OLED, TIM1 capture, TIM3 PWM-DAC,
 *        ADC1 DMA, USART1 RX, UI state). Call once after CubeMX MX_*_Init().
 */
void App_Init(void);

/**
 * @brief Main cooperative application loop. Call continuously inside while (1).
 */
void App_Loop(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_H */

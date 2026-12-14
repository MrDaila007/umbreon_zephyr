/*
 * esp_flash_bridge.h — bench-only ESP8266 flash bridge (CONFIG_APP_ESP_FLASH_BRIDGE)
 *
 * UART0 console commands (never accepted from WiFi):
 *   $ESPFLASH  stop motion, put the ESP into its ROM bootloader, reply
 *              "$ESPFLASH:READY" on UART0, then bridge UART0 <-> UART1 raw at
 *              115200 until the session ends; "$ESPFLASH:DONE,reason=..." is
 *              printed after the ESP was reset and normal operation restored.
 *              "$ESPFLASH:NAK:busy" if the car is not idle, "...:NAK:gpio|uart|mute" if
 *              the ESP control pins are unusable.
 *   $ESPRST    reset the ESP, idle car only ("$ESPRST:OK" / "$ESPRST:NAK:busy|gpio").
 */
#pragma once

#include <stdbool.h>

/* Called by the UART0 debug command thread for every "$..." line. Returns
 * true if the line was an ESP command and has been fully handled (possibly
 * after blocking for the whole session). */
bool esp_flash_bridge_cmd(const char *line);

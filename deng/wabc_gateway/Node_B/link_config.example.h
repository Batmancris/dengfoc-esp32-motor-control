#pragma once
#include <stdint.h>

// Copy this file to link_config.h in each sketch directory and replace these
// placeholder addresses with your own hardware. link_config.h is git-ignored.
// W_AP_MAC is the gateway SoftAP/ESP-NOW interface address (not necessarily the chip MAC).
static const uint8_t W_AP_MAC[6] = {0x02, 0x00, 0x00, 0x00, 0x00, 0x01};
static const uint8_t A_STA_MAC[6] = {0x02, 0x00, 0x00, 0x00, 0x00, 0x02};
static const uint8_t B_STA_MAC[6] = {0x02, 0x00, 0x00, 0x00, 0x00, 0x03};
static const uint8_t C_STA_MAC[6] = {0x02, 0x00, 0x00, 0x00, 0x00, 0x04};
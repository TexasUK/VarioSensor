// Wiring of the diymore ESP32-S3 Mini
#pragma once

#define I2C_SDA_PIN 8           // BMP581
#define I2C_SCL_PIN 9
#define GPS_RX_PIN 4            // from the BN-280's TX
#define GPS_TX_PIN 5            // to the BN-280's RX
#define LINK_RX_PIN 44          // from the display
#define LINK_TX_PIN 43          // to the display
#define SD_SCK_PIN 6
#define SD_MOSI_PIN 7
#define SD_MISO_PIN 10
#define SD_CS_PIN 11

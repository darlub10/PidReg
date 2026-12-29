/**
 * @file SH1106_oledDriver.c
 * @brief SH1106 OLED Display Driver Implementation
 * 
 * Hardware driver for SH1106-based 128x64 OLED displays.
 * Uses I2C communication. SH1106 uses page addressing mode (not horizontal like SSD1306).
 * Display RAM is 132x64 but visible area is 128x64 (column offset +2).
 */

#include <stdio.h>
#include <string.h>
#include "SH1106_oledDriver.h"
#include "esp_log.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "sdkconfig.h"

static const char *TAG = "SH1106";

// I2C Configuration (from Kconfig)
#define I2C_SDA_GPIO CONFIG_OLED_I2C_SDA_GPIO
#define I2C_SCL_GPIO CONFIG_OLED_I2C_SCL_GPIO
#define I2C_FREQ_HZ  CONFIG_OLED_I2C_FREQ_HZ

// SH1106 Configuration
#define OLED_I2C_ADDRESS     0x3C
#define OLED_WIDTH           128
#define OLED_HEIGHT          64
#define SH1106_COLUMN_OFFSET 2 // SH1106 has 132 columns but displays 128 (start at column 2)

// SH1106 Commands (similar to SSD1306 but with differences)
#define SH1106_CMD_DISPLAY_OFF         0xAE
#define SH1106_CMD_DISPLAY_ON          0xAF
#define SH1106_CMD_SET_CONTRAST        0x81
#define SH1106_CMD_DISPLAY_NORMAL      0xA6
#define SH1106_CMD_DISPLAY_INVERSE     0xA7
#define SH1106_CMD_SET_START_LINE      0x40
#define SH1106_CMD_SET_SEGMENT_REMAP   0xA1
#define SH1106_CMD_SET_MULTIPLEX       0xA8
#define SH1106_CMD_SET_COM_SCAN_DEC    0xC8
#define SH1106_CMD_SET_DISPLAY_OFFSET  0xD3
#define SH1106_CMD_SET_COM_PINS        0xDA
#define SH1106_CMD_SET_DISPLAY_CLK_DIV 0xD5
#define SH1106_CMD_SET_PRECHARGE       0xD9
#define SH1106_CMD_SET_VCOM_DESELECT   0xDB
#define SH1106_CMD_CHARGE_PUMP         0x8D
#define SH1106_CMD_SET_PAGE_ADDR       0xB0 // Page addressing (0xB0-0xB7)
#define SH1106_CMD_SET_COLUMN_LOW      0x00 // Lower nibble of column address
#define SH1106_CMD_SET_COLUMN_HIGH     0x10 // Upper nibble of column address

static i2c_master_bus_handle_t s_i2c_bus = NULL;
static i2c_master_dev_handle_t s_i2c_dev = NULL;
static uint8_t s_display_buffer[OLED_WIDTH * OLED_HEIGHT / 8];
static uint8_t s_previous_buffer[OLED_WIDTH * OLED_HEIGHT / 8];
static bool s_full_refresh_needed = true;

// 5x7 font for ASCII characters 32-127 (same as SSD1306)
static const uint8_t font5x7[][5] = {
    {0x00, 0x00, 0x00, 0x00, 0x00}, // 32 (space)
    {0x00, 0x00, 0x5F, 0x00, 0x00}, // 33 !
    {0x00, 0x07, 0x00, 0x07, 0x00}, // 34 "
    {0x14, 0x7F, 0x14, 0x7F, 0x14}, // 35 #
    {0x24, 0x2A, 0x7F, 0x2A, 0x12}, // 36 $
    {0x23, 0x13, 0x08, 0x64, 0x62}, // 37 %
    {0x36, 0x49, 0x55, 0x22, 0x50}, // 38 &
    {0x00, 0x05, 0x03, 0x00, 0x00}, // 39 '
    {0x00, 0x1C, 0x22, 0x41, 0x00}, // 40 (
    {0x00, 0x41, 0x22, 0x1C, 0x00}, // 41 )
    {0x14, 0x08, 0x3E, 0x08, 0x14}, // 42 *
    {0x08, 0x08, 0x3E, 0x08, 0x08}, // 43 +
    {0x00, 0x80, 0x70, 0x00, 0x00}, // 44 , (improved visibility)
    {0x08, 0x08, 0x08, 0x08, 0x08}, // 45 -
    {0x00, 0xC0, 0xC0, 0xC0, 0x00}, // 46 . (3 pixels for better visibility)
    {0x20, 0x10, 0x08, 0x04, 0x02}, // 47 /
    {0x3E, 0x51, 0x49, 0x45, 0x3E}, // 48 0
    {0x00, 0x42, 0x7F, 0x40, 0x00}, // 49 1
    {0x42, 0x61, 0x51, 0x49, 0x46}, // 50 2
    {0x21, 0x41, 0x45, 0x4B, 0x31}, // 51 3
    {0x18, 0x14, 0x12, 0x7F, 0x10}, // 52 4
    {0x27, 0x45, 0x45, 0x45, 0x39}, // 53 5
    {0x3C, 0x4A, 0x49, 0x49, 0x30}, // 54 6
    {0x01, 0x71, 0x09, 0x05, 0x03}, // 55 7
    {0x36, 0x49, 0x49, 0x49, 0x36}, // 56 8
    {0x06, 0x49, 0x49, 0x29, 0x1E}, // 57 9
    {0x00, 0x36, 0x36, 0x00, 0x00}, // 58 :
    {0x00, 0x56, 0x36, 0x00, 0x00}, // 59 ;
    {0x08, 0x14, 0x22, 0x41, 0x00}, // 60 <
    {0x14, 0x14, 0x14, 0x14, 0x14}, // 61 =
    {0x00, 0x41, 0x22, 0x14, 0x08}, // 62 >
    {0x02, 0x01, 0x51, 0x09, 0x06}, // 63 ?
    {0x32, 0x49, 0x79, 0x41, 0x3E}, // 64 @
    {0x7E, 0x11, 0x11, 0x11, 0x7E}, // 65 A
    {0x7F, 0x49, 0x49, 0x49, 0x36}, // 66 B
    {0x3E, 0x41, 0x41, 0x41, 0x22}, // 67 C
    {0x7F, 0x41, 0x41, 0x22, 0x1C}, // 68 D
    {0x7F, 0x49, 0x49, 0x49, 0x41}, // 69 E
    {0x7F, 0x09, 0x09, 0x09, 0x01}, // 70 F
    {0x3E, 0x41, 0x49, 0x49, 0x7A}, // 71 G
    {0x7F, 0x08, 0x08, 0x08, 0x7F}, // 72 H
    {0x00, 0x41, 0x7F, 0x41, 0x00}, // 73 I
    {0x20, 0x40, 0x41, 0x3F, 0x01}, // 74 J
    {0x7F, 0x08, 0x14, 0x22, 0x41}, // 75 K
    {0x7F, 0x40, 0x40, 0x40, 0x40}, // 76 L
    {0x7F, 0x02, 0x0C, 0x02, 0x7F}, // 77 M
    {0x7F, 0x04, 0x08, 0x10, 0x7F}, // 78 N
    {0x3E, 0x41, 0x41, 0x41, 0x3E}, // 79 O
    {0x7F, 0x09, 0x09, 0x09, 0x06}, // 80 P
    {0x3E, 0x41, 0x51, 0x21, 0x5E}, // 81 Q
    {0x7F, 0x09, 0x19, 0x29, 0x46}, // 82 R
    {0x46, 0x49, 0x49, 0x49, 0x31}, // 83 S
    {0x01, 0x01, 0x7F, 0x01, 0x01}, // 84 T
    {0x3F, 0x40, 0x40, 0x40, 0x3F}, // 85 U
    {0x1F, 0x20, 0x40, 0x20, 0x1F}, // 86 V
    {0x3F, 0x40, 0x38, 0x40, 0x3F}, // 87 W
    {0x63, 0x14, 0x08, 0x14, 0x63}, // 88 X
    {0x07, 0x08, 0x70, 0x08, 0x07}, // 89 Y
    {0x61, 0x51, 0x49, 0x45, 0x43}, // 90 Z
    {0x00, 0x7F, 0x41, 0x41, 0x00}, // 91 [
    {0x02, 0x04, 0x08, 0x10, 0x20}, // 92 backslash
    {0x00, 0x41, 0x41, 0x7F, 0x00}, // 93 ]
    {0x04, 0x02, 0x01, 0x02, 0x04}, // 94 ^
    {0x40, 0x40, 0x40, 0x40, 0x40}, // 95 _
    {0x00, 0x01, 0x02, 0x04, 0x00}, // 96 `
    {0x20, 0x54, 0x54, 0x54, 0x78}, // 97 a
    {0x7F, 0x48, 0x44, 0x44, 0x38}, // 98 b
    {0x38, 0x44, 0x44, 0x44, 0x20}, // 99 c
    {0x38, 0x44, 0x44, 0x48, 0x7F}, // 100 d
    {0x38, 0x54, 0x54, 0x54, 0x18}, // 101 e
    {0x08, 0x7E, 0x09, 0x01, 0x02}, // 102 f
    {0x0C, 0x52, 0x52, 0x52, 0x3E}, // 103 g
    {0x7F, 0x08, 0x04, 0x04, 0x78}, // 104 h
    {0x00, 0x44, 0x7D, 0x40, 0x00}, // 105 i
    {0x20, 0x40, 0x44, 0x3D, 0x00}, // 106 j
    {0x7F, 0x10, 0x28, 0x44, 0x00}, // 107 k
    {0x00, 0x41, 0x7F, 0x40, 0x00}, // 108 l
    {0x7C, 0x04, 0x18, 0x04, 0x78}, // 109 m
    {0x7C, 0x08, 0x04, 0x04, 0x78}, // 110 n
    {0x38, 0x44, 0x44, 0x44, 0x38}, // 111 o
    {0x7C, 0x14, 0x14, 0x14, 0x08}, // 112 p
    {0x08, 0x14, 0x14, 0x18, 0x7C}, // 113 q
    {0x7C, 0x08, 0x04, 0x04, 0x08}, // 114 r
    {0x48, 0x54, 0x54, 0x54, 0x20}, // 115 s
    {0x04, 0x3F, 0x44, 0x40, 0x20}, // 116 t
    {0x3C, 0x40, 0x40, 0x20, 0x7C}, // 117 u
    {0x1C, 0x20, 0x40, 0x20, 0x1C}, // 118 v
    {0x3C, 0x40, 0x30, 0x40, 0x3C}, // 119 w
    {0x44, 0x28, 0x10, 0x28, 0x44}, // 120 x
    {0x0C, 0x50, 0x50, 0x50, 0x3C}, // 121 y
    {0x44, 0x64, 0x54, 0x4C, 0x44}, // 122 z
    {0x00, 0x08, 0x36, 0x41, 0x00}, // 123 {
    {0x00, 0x00, 0x7F, 0x00, 0x00}, // 124 |
    {0x00, 0x41, 0x36, 0x08, 0x00}, // 125 }
    {0x10, 0x08, 0x08, 0x10, 0x08}, // 126 ~
};

// I2C retry configuration
#define I2C_MAX_RETRIES    3
#define I2C_RETRY_DELAY_MS 5

// Helper function to send command to SH1106 with retry
static esp_err_t sh1106_write_command(uint8_t cmd)
{
    for (int retry = 0; retry < I2C_MAX_RETRIES; retry++)
    {
        uint8_t data[2] = {0x00, cmd}; // 0x00 = command mode
        esp_err_t ret = i2c_master_transmit(s_i2c_dev, data, 2, 1000 / portTICK_PERIOD_MS);
        if (ret == ESP_OK)
        {
            return ESP_OK;
        }
        ESP_LOGW(TAG,
                 "I2C command retry %d/%d failed: %s",
                 retry + 1,
                 I2C_MAX_RETRIES,
                 esp_err_to_name(ret));
        vTaskDelay(pdMS_TO_TICKS(I2C_RETRY_DELAY_MS));
    }
    ESP_LOGE(TAG, "I2C command failed after %d retries", I2C_MAX_RETRIES);
    return ESP_ERR_TIMEOUT;
}

/* Helper: send data to SH1106 with retry */
static esp_err_t sh1106_write_data(const uint8_t *data, size_t len)
{
    // Stack buffer instead of malloc/free per call (max one OLED page + control byte).
    if (len > 128)
    {
        return ESP_ERR_INVALID_SIZE;
    }

    uint8_t buffer[129];
    buffer[0] = 0x40; // 0x40 = data mode
    memcpy(buffer + 1, data, len);

    for (int retry = 0; retry < I2C_MAX_RETRIES; retry++)
    {
        esp_err_t ret = i2c_master_transmit(s_i2c_dev, buffer, len + 1, 1000 / portTICK_PERIOD_MS);

        if (ret == ESP_OK)
        {
            return ESP_OK;
        }
        ESP_LOGW(TAG,
                 "I2C data retry %d/%d failed: %s",
                 retry + 1,
                 I2C_MAX_RETRIES,
                 esp_err_to_name(ret));
        vTaskDelay(pdMS_TO_TICKS(I2C_RETRY_DELAY_MS));
    }
    ESP_LOGE(TAG, "I2C data failed after %d retries", I2C_MAX_RETRIES);
    return ESP_ERR_TIMEOUT;
}

/* Helper: update display - SH1106 uses page addressing mode */
static void sh1106_update_display(void)
{
    // SH1106 uses page addressing, need to set page and column for each line
    for (uint8_t page = 0; page < 8; page++)
    {
        bool page_changed = s_full_refresh_needed;

        if (!s_full_refresh_needed)
        {
            // Check if this page has changed
            uint16_t page_offset = page * OLED_WIDTH;
            for (uint8_t col = 0; col < OLED_WIDTH; col++)
            {
                if (s_display_buffer[page_offset + col] != s_previous_buffer[page_offset + col])
                {
                    page_changed = true;
                    break;
                }
            }
        }

        if (page_changed)
        {
            // Set page address (0xB0 - 0xB7)
            sh1106_write_command(SH1106_CMD_SET_PAGE_ADDR | page);

            // Set column address (with offset for SH1106)
            uint8_t col = SH1106_COLUMN_OFFSET;
            sh1106_write_command(SH1106_CMD_SET_COLUMN_LOW | (col & 0x0F));
            sh1106_write_command(SH1106_CMD_SET_COLUMN_HIGH | ((col >> 4) & 0x0F));

            // Send page data
            uint16_t offset = page * OLED_WIDTH;
            sh1106_write_data(&s_display_buffer[offset], OLED_WIDTH);
        }
    }

    memcpy(s_previous_buffer, s_display_buffer, sizeof(s_display_buffer));
    s_full_refresh_needed = false;
}

/* Helper: draw character at position */
static void draw_char(uint8_t x, uint8_t y, char c)
{
    if (c < 32 || c > 126)
    {
        c = '?';
    }

    uint8_t char_index = c - 32;
    uint8_t page = y / 8;

    // Draw 5 columns of character
    for (int col = 0; col < 5; col++)
    {
        if (x + col < OLED_WIDTH)
        {
            uint16_t offset = page * OLED_WIDTH + x + col;
            if (offset < sizeof(s_display_buffer))
            {
                s_display_buffer[offset] = font5x7[char_index][col];
            }
        }
    }

    // Add spacing
    if (x + 5 < OLED_WIDTH)
    {
        uint16_t offset = page * OLED_WIDTH + x + 5;
        if (offset < sizeof(s_display_buffer))
        {
            s_display_buffer[offset] = 0x00;
        }
    }
}

esp_err_t sh1106_init(void)
{
    esp_err_t ret;

    ESP_LOGI(TAG, "Initializing SH1106 OLED display");
    ESP_LOGI(TAG,
             "I2C pins: SDA=GPIO%d, SCL=GPIO%d, Freq=%d Hz",
             I2C_SDA_GPIO,
             I2C_SCL_GPIO,
             I2C_FREQ_HZ);

    // Initialize I2C bus
    i2c_master_bus_config_t bus_config = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = I2C_SDA_GPIO,
        .scl_io_num = I2C_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    ret = i2c_new_master_bus(&bus_config, &s_i2c_bus);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to create I2C bus: %s", esp_err_to_name(ret));
        return ret;
    }

    // Add SH1106 device to I2C bus
    i2c_device_config_t dev_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = OLED_I2C_ADDRESS,
        .scl_speed_hz = I2C_FREQ_HZ,
    };

    ret = i2c_master_bus_add_device(s_i2c_bus, &dev_config, &s_i2c_dev);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to add I2C device: %s", esp_err_to_name(ret));
        return ret;
    }

    // Wait for display power-up
    vTaskDelay(pdMS_TO_TICKS(100));

    // Initialize SH1106 with command sequence
    sh1106_write_command(SH1106_CMD_DISPLAY_OFF);
    sh1106_write_command(SH1106_CMD_SET_DISPLAY_CLK_DIV);
    sh1106_write_command(0x80);
    sh1106_write_command(SH1106_CMD_SET_MULTIPLEX);
    sh1106_write_command(0x3F); // 64 rows
    sh1106_write_command(SH1106_CMD_SET_DISPLAY_OFFSET);
    sh1106_write_command(0x00);
    sh1106_write_command(SH1106_CMD_SET_START_LINE | 0x00);
    sh1106_write_command(SH1106_CMD_CHARGE_PUMP);
    sh1106_write_command(0x14);                         // Enable charge pump
    sh1106_write_command(SH1106_CMD_SET_SEGMENT_REMAP); // Reverse column mapping
    sh1106_write_command(SH1106_CMD_SET_COM_SCAN_DEC);  // Reverse COM scan direction
    sh1106_write_command(SH1106_CMD_SET_COM_PINS);
    sh1106_write_command(0x12); // Alternative COM pin configuration
    sh1106_write_command(SH1106_CMD_SET_CONTRAST);
    sh1106_write_command(0xCF); // Max contrast
    sh1106_write_command(SH1106_CMD_SET_PRECHARGE);
    sh1106_write_command(0xF1);
    sh1106_write_command(SH1106_CMD_SET_VCOM_DESELECT);
    sh1106_write_command(0x40);
    sh1106_write_command(SH1106_CMD_DISPLAY_NORMAL);
    sh1106_write_command(SH1106_CMD_DISPLAY_ON);

    // Clear display buffers
    memset(s_display_buffer, 0, sizeof(s_display_buffer));
    memset(s_previous_buffer, 0, sizeof(s_previous_buffer));
    s_full_refresh_needed = true;

    ESP_LOGI(TAG, "SH1106 display initialized successfully");
    return ESP_OK;
}

void sh1106_clear(void)
{
    if (s_i2c_dev == NULL)
    {
        ESP_LOGW(TAG, "SH1106 not initialized");
        return;
    }

    memset(s_display_buffer, 0, sizeof(s_display_buffer));
    s_full_refresh_needed = true;
    sh1106_update_display();
}

void sh1106_text(const char *text, uint8_t line)
{
    if (s_i2c_dev == NULL)
    {
        ESP_LOGW(TAG, "SH1106 not initialized");
        return;
    }

    uint8_t x = 0;
    uint8_t y = line * 8;

    // Clear the line first
    uint8_t page = line;
    if (page < 8)
    {
        uint16_t offset = page * OLED_WIDTH;
        memset(&s_display_buffer[offset], 0, OLED_WIDTH);
    }

    // Draw characters
    while (*text && x < OLED_WIDTH - 6)
    {
        draw_char(x, y, *text);
        text++;
        x += 6;
    }
}

void sh1106_update(void)
{
    if (s_i2c_dev == NULL)
    {
        ESP_LOGW(TAG, "SH1106 not initialized");
        return;
    }

    sh1106_update_display();
}

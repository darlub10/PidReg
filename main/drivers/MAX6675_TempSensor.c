/*
 * MAX6675 Thermocouple-to-Digital Converter Driver Implementation
 * 
 * Hardware SPI communication in blocking mode (no interrupts).
 * SPI Configuration: Mode 0, MSB first, max 4.3 MHz
 */

#include "MAX6675_TempSensor.h"
#include <math.h>
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

static const char *TAG = "MAX6675";

/* Hardware SPI Pin Configuration 
 * MAX6675 Pinout:
 *   SO (Serial Out) → MISO (GPIO 2)
 *   CS (Chip Select) → CS (GPIO 5) - Active LOW
 *   SCK (Serial Clock) → SCK (GPIO 3) - Data valid on falling edge
 *   GND → Ground
 *   VCC → 3.3V or 5V
 */
/* Hardware SPI Host Selection (from Kconfig) */
#if (CONFIG_MAX6675_SPI_HOST == 0)
    #define MAX6675_SPI_HOST SPI1_HOST
#elif (CONFIG_MAX6675_SPI_HOST == 1)
    #define MAX6675_SPI_HOST SPI2_HOST
#elif (CONFIG_MAX6675_SPI_HOST == 2)
    /* Some ESP32-C6 SDKs may not expose SPI3_HOST; fall back gracefully */
    #ifdef SPI3_HOST
        #define MAX6675_SPI_HOST SPI3_HOST
    #else
        #define MAX6675_SPI_HOST SPI2_HOST
    #endif
#else
    #error "Invalid CONFIG_MAX6675_SPI_HOST value"
#endif

/* Hardware SPI Pin Configuration 
 * MAX6675 Pinout:
 *   SO (Serial Out) → MISO
 *   CS (Chip Select) → CS (Active LOW)
 *   SCK (Serial Clock) → SCK (data valid on falling edge)
 */
#define MAX6675_PIN_MISO ((gpio_num_t)CONFIG_MAX6675_PIN_MISO)
#define MAX6675_PIN_CS   ((gpio_num_t)CONFIG_MAX6675_PIN_CS)
#define MAX6675_PIN_SCK  ((gpio_num_t)CONFIG_MAX6675_PIN_SCK)

/* SPI Configuration
 * MAX6675 outputs data on falling edge of SCK
 * ESP32 samples on rising edge with Mode 0
 * Maximum clock: 4.3 MHz, using 1 MHz for reliability
 */
#define MAX6675_SPI_CLOCK_HZ CONFIG_MAX6675_SPI_CLOCK_HZ
#define MAX6675_SPI_MODE     0 // CPOL=0, CPHA=0

/* MAX6675 Data Format (16-bit read) */
#define MAX6675_BIT_THERMOCOUPLE_OPEN 2      // Bit 2: 1 = open circuit (no thermocouple)
#define MAX6675_DATA_SHIFT            3      // Temperature data starts at bit 3
#define MAX6675_DATA_MASK             0x1FFF // 13 bits after shift (12-bit temp + status bits)
#define MAX6675_TEMP_RESOLUTION       0.25f  // 0.25°C per LSB

/* Timing */
#define MAX6675_CONVERSION_TIME_MS CONFIG_MAX6675_CONVERSION_TIME_MS
#define MAX6675_POWERUP_DELAY_MS   250 // Initial power-up delay

// Some build environments may not expose CONFIG_MAX6675_PIN_MOSI (older sdkconfig); provide a safe default
#ifndef CONFIG_MAX6675_PIN_MOSI
    #define CONFIG_MAX6675_PIN_MOSI (-1)
#endif

/* State and Statistics */
static spi_device_handle_t spi_handle = NULL;
static bool sensor_initialized = false;
static float last_reading = NAN; // No valid reading yet (NAN cannot be mistaken for real data)
static uint32_t success_count = 0;
static uint32_t failed_count = 0;

/**
 * @brief Read 16-bit data from MAX6675 via SPI
 * 
 * @param[out] data Pointer to store 16-bit raw data
 * @return ESP_OK on success, error code otherwise
 */
static esp_err_t max6675_read_raw(uint16_t *data)
{
    // Allow raw read during initialization before sensor_initialized is set
    if (spi_handle == NULL)
    {
        return ESP_ERR_INVALID_STATE;
    }

    // MAX6675 requires reading 16 bits with CS LOW throughout
    // We send dummy bytes (0xFF) while clocking data in
    uint8_t rx_data[2] = {0};
    uint8_t tx_data[2] = {0xFF, 0xFF};

    spi_transaction_t trans = {
        .length = 16,         // 16 bits total
        .tx_buffer = tx_data, // Send dummy data to generate clock
        .rx_buffer = rx_data, // Receive 16-bit response
    };

    esp_err_t ret = spi_device_polling_transmit(spi_handle, &trans);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "SPI read failed: %s", esp_err_to_name(ret));
        return ret;
    }

    // Extract 16-bit value from rx_buffer (MSB first)
    *data = (rx_data[0] << 8) | rx_data[1];

    ESP_LOGD(TAG, "MAX6675 raw data: 0x%04X", *data);

    return ESP_OK;
}

/**
 * @brief Convert raw MAX6675 data to temperature
 * 
 * @param raw_data 16-bit raw data from MAX6675
 * @param[out] temp_c Pointer to store temperature in Celsius
 * @return ESP_OK on success, error code on failure
 */
static esp_err_t max6675_parse_data(uint16_t raw_data, float *temp_c)
{
    // Check thermocouple connection (bit 2)
    if (raw_data & (1 << MAX6675_BIT_THERMOCOUPLE_OPEN))
    {
        ESP_LOGW(TAG, "Thermocouple open circuit detected (raw: 0x%04X)", raw_data);
        return ESP_ERR_NOT_FOUND;
    }

    // Extract temperature data (bits [14:3])
    uint16_t temp_raw = (raw_data >> MAX6675_DATA_SHIFT) & 0x0FFF; // 12-bit temperature

    // Convert to Celsius (0.25°C resolution)
    *temp_c = (float)temp_raw * MAX6675_TEMP_RESOLUTION;

    // Sanity check: the 12-bit raw value can only produce 0..1023.75°C
    // (0x000..0xFFF * 0.25°C), so the lower bound is unreachable; the upper
    // bound is kept as a defensive sanity limit.
    if (*temp_c < -10.0f || *temp_c > 1100.0f)
    {
        ESP_LOGW(TAG, "Temperature out of range: %.2f°C (raw: 0x%04X)", *temp_c, raw_data);
        return ESP_ERR_INVALID_RESPONSE;
    }

    return ESP_OK;
}

esp_err_t max6675_init(void)
{
    // Idempotent: the retry path in temp_measurement calls init again after
    // transient read failures; re-adding the SPI device would leak/overwrite
    // the existing registration.
    if (sensor_initialized)
    {
        return ESP_OK;
    }

    ESP_LOGI(TAG, "Initializing MAX6675 thermocouple sensor");
    ESP_LOGI(TAG,
             "Pin configuration: MISO=GPIO%d, MOSI=GPIO%d, CS=GPIO%d, SCK=GPIO%d",
             MAX6675_PIN_MISO,
             (int)CONFIG_MAX6675_PIN_MOSI,
             MAX6675_PIN_CS,
             MAX6675_PIN_SCK);
    ESP_LOGI(TAG, "SPI configuration: %d Hz, Mode %d", MAX6675_SPI_CLOCK_HZ, MAX6675_SPI_MODE);

    // SPI bus configuration
    spi_bus_config_t bus_cfg = {
        .miso_io_num = MAX6675_PIN_MISO,
        .mosi_io_num =
            (int)CONFIG_MAX6675_PIN_MOSI, // Unused by MAX6675, set for shared bus compatibility
        .sclk_io_num = MAX6675_PIN_SCK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 16, // 16-bit transfers
    };

    // Initialize SPI bus
    esp_err_t ret = spi_bus_initialize(MAX6675_SPI_HOST, &bus_cfg, SPI_DMA_DISABLED);
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE)
    { // Already initialized is OK
        ESP_LOGE(TAG, "SPI bus init failed: %s", esp_err_to_name(ret));
        return ret;
    }

    // SPI device configuration for MAX6675
    // MAX6675 outputs data on falling edge of SCK, ESP32 samples on rising edge
    // This requires SPI Mode 0 (CPOL=0, CPHA=0)
    spi_device_interface_config_t dev_cfg = {
        .clock_speed_hz = MAX6675_SPI_CLOCK_HZ,
        .mode = 0, // SPI Mode 0: CPOL=0, CPHA=0
        .spics_io_num = MAX6675_PIN_CS,
        .queue_size = 1,
        .flags = 0,            // Full duplex mode (send dummy data to clock)
        .cs_ena_pretrans = 1,  // Keep CS active for 1 cycle before transfer
        .cs_ena_posttrans = 1, // Keep CS active for 1 cycle after transfer
    };

    // Add device to SPI bus
    ret = spi_bus_add_device(MAX6675_SPI_HOST, &dev_cfg, &spi_handle);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "SPI device add failed: %s", esp_err_to_name(ret));
        spi_bus_free(MAX6675_SPI_HOST);
        return ret;
    }

    // Wait for sensor power-up
    vTaskDelay(pdMS_TO_TICKS(MAX6675_POWERUP_DELAY_MS));

    // Test read to verify sensor presence
    uint16_t test_data;
    ret = max6675_read_raw(&test_data);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Sensor test read failed: %s", esp_err_to_name(ret));
        spi_bus_remove_device(spi_handle);
        spi_bus_free(MAX6675_SPI_HOST);
        spi_handle = NULL;
        return ESP_ERR_NOT_FOUND;
    }

    // Check if thermocouple is connected
    float test_temp;
    ret = max6675_parse_data(test_data, &test_temp);
    if (ret != ESP_OK)
    {
        ESP_LOGW(TAG, "Thermocouple may not be connected (error: %s)", esp_err_to_name(ret));
        // Continue anyway - thermocouple might be connected later
    }
    else
    {
        ESP_LOGI(TAG, "MAX6675 initialized, initial temperature: %.2f°C", test_temp);
        last_reading = test_temp;
    }

    sensor_initialized = true;
    success_count = 0;
    failed_count = 0;

    return ESP_OK;
}

esp_err_t max6675_start_conversion(void)
{
    if (!sensor_initialized)
    {
        ESP_LOGW(TAG, "start_conversion: Sensor not initialized");
        return ESP_ERR_INVALID_STATE;
    }

    // The MAX6675 converts continuously, so there is no conversion to start
    // and no dummy SPI transaction is needed; read_result() performs the
    // actual (single) SPI read and validates the response.
    return ESP_OK;
}

esp_err_t max6675_read_result(float *temp_c)
{
    if (!sensor_initialized)
    {
        ESP_LOGW(TAG, "read_result: Sensor not initialized");
        return ESP_ERR_INVALID_STATE;
    }

    if (temp_c == NULL)
    {
        ESP_LOGE(TAG, "read_result: NULL pointer");
        return ESP_ERR_INVALID_ARG;
    }

    // Read raw data
    uint16_t raw_data;
    esp_err_t ret = max6675_read_raw(&raw_data);
    if (ret != ESP_OK)
    {
        failed_count++;
        ESP_LOGE(TAG, "read_result: SPI read failed (%lu failures)", failed_count);
        return ret;
    }

    // Parse temperature
    ret = max6675_parse_data(raw_data, temp_c);
    if (ret != ESP_OK)
    {
        failed_count++;
        ESP_LOGW(
            TAG, "read_result: Parse failed, raw=0x%04X (%lu failures)", raw_data, failed_count);
        return ret;
    }

    // Success
    last_reading = *temp_c;
    success_count++;

    // Log periodically (every 100 successful reads)
    if (success_count % 100 == 0)
    {
        ESP_LOGI(TAG,
                 "Temperature: %.2f°C (success: %lu, failed: %lu)",
                 *temp_c,
                 success_count,
                 failed_count);
    }

    return ESP_OK;
}

esp_err_t max6675_read_primary(float *temp_c)
{
    if (!sensor_initialized)
    {
        return ESP_ERR_INVALID_STATE;
    }

    // Start conversion (verify sensor)
    esp_err_t ret = max6675_start_conversion();
    if (ret != ESP_OK)
    {
        return ret;
    }

    // Wait for conversion
    vTaskDelay(pdMS_TO_TICKS(MAX6675_CONVERSION_TIME_MS + 50));

    // Read result
    return max6675_read_result(temp_c);
}

float max6675_get_last_reading(void)
{
    return last_reading;
}

bool max6675_is_available(void)
{
    return sensor_initialized;
}

void max6675_get_stats(uint32_t *success, uint32_t *failed)
{
    if (success != NULL)
    {
        *success = success_count;
    }
    if (failed != NULL)
    {
        *failed = failed_count;
    }
}

void max6675_reset_stats(void)
{
    success_count = 0;
    failed_count = 0;
    ESP_LOGI(TAG, "Statistics reset");
}

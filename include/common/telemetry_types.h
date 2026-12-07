#pragma once

#include <atomic>
#include <stdint.h>
#include <time.h>

namespace Telemetry {

    /**
     * @brief Raw I2C sensor measurements acquired periodically by I2cSensorTask.
     */
    struct I2cSensorSample {
        int64_t monotonic_us = 0;     // Monotonic timestamp from esp_timer_get_time()
        float   voltage_v    = 0.0f;  // INA219 bus voltage (V)
        float   current_a    = 0.0f;  // INA219 current (A)
        float   light_lux    = 0.0f;  // BH1750 illuminance (lux)
        bool    power_valid  = false; // True if INA219 reading is valid
        bool    light_valid  = false; // True if BH1750 reading is valid
    };

    /**
     * @brief Raw SPI sensor measurement acquired periodically by SpiSensorTask (GY-BMP280).
     */
    struct SpiSensorSample {
        int64_t monotonic_us   = 0;     // Monotonic timestamp from esp_timer_get_time()
        float   ambient_temp_c = 0.0f;  // GY-BMP280 ambient temperature (C)
        float   pressure_hpa   = 0.0f;  // GY-BMP280 barometric pressure (hPa)
        bool    ambient_valid  = false; // True if BMP280 temperature reading is valid
        bool    pressure_valid = false; // True if BMP280 pressure reading is valid
    };

    /**
     * @brief Raw 1-Wire sensor measurement acquired periodically by OneWireSensorTask (DS18B20).
     */
    struct OneWireSensorSample {
        int64_t monotonic_us  = 0;     // Monotonic timestamp from esp_timer_get_time()
        float   temperature_c = 0.0f;  // DS18B20 panel surface temperature (C)
        bool    temp_valid    = false; // True if DS18B20 reading is valid
    };

    /**
     * @brief Processed telemetry produced by Monitoring Task for Storage and UDP.
     */
    struct ProcessedTelemetry {
        int64_t  monotonic_us          = 0;     // Monotonic timestamp (us)
        time_t   epoch_sec             = 0;     // Wall-clock Unix epoch (0 if not synced)
        bool     time_synced           = false; // True when RTC time is synced
        float    voltage_v             = 0.0f;  // Solar panel voltage (V)
        float    current_a             = 0.0f;  // Solar panel current (A)
        float    power_w               = 0.0f;  // Instantaneous electrical power P = V * I (W)
        double   energy_wh             = 0.0;   // Accumulated energy E = sum(P * dt_hours) (Wh)
        float    temperature_c         = 0.0f;  // Panel surface temperature from DS18B20 (C)
        float    ambient_temp_c        = 0.0f;  // Ambient temperature from GY-BMP280 (C)
        float    pressure_hpa          = 0.0f;  // Barometric pressure from GY-BMP280 (hPa)
        float    light_lux             = 0.0f;  // Ambient light intensity (lux)
        bool     power_valid           = false;
        bool     temp_valid            = false;
        bool     ambient_valid         = false;
        bool     pressure_valid        = false;
        bool     light_valid           = false;
        bool     lcd_backlight         = true;
        bool     sd_logging            = true;
        uint32_t telemetry_interval_ms = 2000;
        uint8_t  ap_clients            = 0;
    };

    /**
     * @brief Storage-only telemetry fields required to preserve CSV records.
     */
    struct StorageTelemetry {
        int64_t monotonic_us = 0;
        time_t  epoch_sec = 0;
        bool    time_synced = false;
        float   voltage_v = 0.0f;
        float   current_a = 0.0f;
        float   power_w = 0.0f;
        double  energy_wh = 0.0;
        float   temperature_c = 0.0f;
        float   ambient_temp_c = 0.0f;
        float   pressure_hpa = 0.0f;
        float   light_lux = 0.0f;
        bool    power_valid = false;
        bool    temp_valid = false;
        bool    ambient_valid = false;
        bool    pressure_valid = false;
        bool    light_valid = false;
    };

    static_assert(sizeof(StorageTelemetry) == 64,
                  "StorageTelemetry must remain 64 bytes on the target");

    /**
     * @brief Remote control commands sent from Node-RED over UDP to ESP32.
     */
    enum class ControlCommandType : uint8_t {
        SET_LCD_BACKLIGHT = 0,
        RESET_ENERGY,
        SET_SD_LOGGING,
        SET_TELEMETRY_INTERVAL,
        SYNC_TIME
    };

    struct ControlCommand {
        ControlCommandType type       = ControlCommandType::SET_LCD_BACKLIGHT;
        bool               bool_val   = false;
        uint32_t           uint32_val = 0;
        int64_t            int64_val  = 0;
    };

    /**
     * @brief Lock-free shared status & control flags updated by tasks and shown on LCD/Serial.
     */
    struct SystemHealthStatus {
        std::atomic<bool>     ap_active{false};
        std::atomic<uint8_t>  ap_clients{0};
        std::atomic<bool>     udp_ready{false};
        std::atomic<bool>     sd_available{false};
        std::atomic<bool>     sd_logging_enabled{true};
        std::atomic<bool>     lcd_backlight{true};
        std::atomic<uint32_t> telemetry_interval_ms{2000};
        std::atomic<bool>     time_synced{false};
    };

} // namespace Telemetry

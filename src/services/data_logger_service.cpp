#include "services/data_logger_service.h"

#include <Arduino.h>
#include <stdio.h>
#include <time.h>

#include "config/system_config.h"

namespace {
    constexpr const char* CSV_HEADER =
        "timestamp,voltage,current,power,energy,temperature,ambient_temperature,pressure,light_intensity";
} // namespace

DataLoggerService::DataLoggerService(SdCardDriver& sd_driver, const char* csv_file_path)
    : sd_driver_(sd_driver), csv_file_path_(csv_file_path) {}

bool DataLoggerService::begin() {
    header_verified_ = false;
    last_retry_ms_ = millis();

    if (!sd_driver_.begin()) {
        return false;
    }

    if (!sd_driver_.ensureHeader(csv_file_path_, CSV_HEADER)) {
        return false;
    }

    header_verified_ = true;
    return true;
}

bool DataLoggerService::appendRecord(const Telemetry::StorageTelemetry& record) {
    if (!sd_driver_.isAvailable()) {
        const uint32_t now_ms = millis();
        if (now_ms - last_retry_ms_ < SystemConfig::SD_RETRY_INTERVAL_MS) {
            return false;
        }
        if (!begin()) {
            return false;
        }
    }

    if (!header_verified_) {
        if (!sd_driver_.ensureHeader(csv_file_path_, CSV_HEADER)) {
            return false;
        }
        header_verified_ = true;
    }

    char ts_buf[32];
    char v_buf[16];
    char i_buf[16];
    char p_buf[16];
    char t_buf[16];
    char ta_buf[16];
    char pr_buf[16];
    char l_buf[16];

    formatTimestamp(record, ts_buf, sizeof(ts_buf));
    formatFloatOrNaN(record.voltage_v, record.power_valid, 3, v_buf, sizeof(v_buf));
    formatFloatOrNaN(record.current_a, record.power_valid, 4, i_buf, sizeof(i_buf));
    formatFloatOrNaN(record.power_w, record.power_valid, 3, p_buf, sizeof(p_buf));
    formatFloatOrNaN(record.temperature_c, record.temp_valid, 2, t_buf, sizeof(t_buf));
    formatFloatOrNaN(record.ambient_temp_c, record.ambient_valid, 2, ta_buf, sizeof(ta_buf));
    formatFloatOrNaN(record.pressure_hpa, record.pressure_valid, 2, pr_buf, sizeof(pr_buf));
    formatFloatOrNaN(record.light_lux, record.light_valid, 1, l_buf, sizeof(l_buf));

    char row[200];
    const int len = snprintf(row,
                             sizeof(row),
                             "%s,%s,%s,%s,%.6f,%s,%s,%s,%s",
                             ts_buf,
                             v_buf,
                             i_buf,
                             p_buf,
                             record.energy_wh,
                             t_buf,
                             ta_buf,
                             pr_buf,
                             l_buf);
    if (len <= 0 || static_cast<size_t>(len) >= sizeof(row)) {
        return false;
    }

    if (!sd_driver_.appendLine(csv_file_path_, row)) {
        header_verified_ = false;
        return false;
    }

    return true;
}

void DataLoggerService::formatTimestamp(const Telemetry::StorageTelemetry& record,
                                        char* buffer,
                                        size_t buffer_size) {
    if (record.time_synced && record.epoch_sec > 0) {
        struct tm tm_info;
        if (localtime_r(&record.epoch_sec, &tm_info) != nullptr) {
            if (strftime(buffer, buffer_size, "%Y-%m-%dT%H:%M:%S", &tm_info) > 0) {
                return;
            }
        }
    }

    const unsigned long uptime_sec =
        static_cast<unsigned long>(record.monotonic_us / 1000000LL);
    snprintf(buffer, buffer_size, "UPTIME_%06lus", uptime_sec);
}

void DataLoggerService::formatFloatOrNaN(float value,
                                         bool valid,
                                         uint8_t decimals,
                                         char* buffer,
                                         size_t buffer_size) {
    if (!valid) {
        snprintf(buffer, buffer_size, "NaN");
        return;
    }
    snprintf(buffer, buffer_size, "%.*f", decimals, value);
}

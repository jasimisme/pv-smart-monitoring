#pragma once

#include <stdint.h>

#include "drivers/sd_card_driver.h"
#include "interfaces/storage_interface.h"

/**
 * @brief Formats and persists timestamped solar telemetry records as CSV on MicroSD.
 *
 * Handles missing/removed SD cards gracefully with rate-limited remount attempts
 * so the rest of the monitoring system continues operating normally.
 */
class DataLoggerService : public IStorage {
public:
    DataLoggerService(SdCardDriver& sd_driver, const char* csv_file_path);

    bool begin() override;
    bool isAvailable() const override { return sd_driver_.isAvailable(); }
    bool appendRecord(const Telemetry::StorageTelemetry& record) override;

private:
    static void formatTimestamp(const Telemetry::StorageTelemetry& record,
                                char* buffer,
                                size_t buffer_size);
    static void formatFloatOrNaN(float value,
                                 bool valid,
                                 uint8_t decimals,
                                 char* buffer,
                                 size_t buffer_size);

    SdCardDriver& sd_driver_;
    const char* csv_file_path_;
    bool header_verified_ = false;
    uint32_t last_retry_ms_ = 0;
};

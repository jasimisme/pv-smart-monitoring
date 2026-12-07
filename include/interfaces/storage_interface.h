#pragma once

#include "common/telemetry_types.h"

/**
 * @brief Minimal interface for local telemetry persistence (e.g. MicroSD CSV).
 */
class IStorage {
public:
    virtual ~IStorage() = default;

    /**
     * @brief Mount storage medium and prepare target record file.
     * @return true if storage is mounted and ready.
     */
    virtual bool begin() = 0;

    /**
     * @brief Check whether the storage medium is currently available.
     */
    virtual bool isAvailable() const = 0;

    /**
     * @brief Append one processed telemetry record to persistent storage.
     * @return true if the record was written and flushed successfully.
     */
    virtual bool appendRecord(const Telemetry::StorageTelemetry& record) = 0;
};

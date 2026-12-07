#include "tasks/storage_task.h"

#include <Arduino.h>

void storageTaskFunction(void* pvParameters) {
    auto* ctx = static_cast<StorageTaskContext*>(pvParameters);
    if (ctx == nullptr || ctx->storage_queue == nullptr || ctx->storage == nullptr) {
        Serial.println("[StorageTask] Invalid context, deleting task");
        vTaskDelete(nullptr);
        return;
    }

    Telemetry::StorageTelemetry record{};

    for (;;) {
        if (xQueueReceive(ctx->storage_queue, &record, portMAX_DELAY) != pdTRUE) {
            continue;
        }

        const bool ok = ctx->storage->appendRecord(record);
        if (ctx->health != nullptr) {
            ctx->health->sd_available.store(ctx->storage->isAvailable());
        }

        if (!ok) {
            Serial.println("[StorageTask] SD write failed or card unavailable");
        }
    }
}

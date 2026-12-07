#include "app/app.h"

#include <Arduino.h>
#include <IPAddress.h>
#include <SPI.h>
#include <Wire.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include "common/telemetry_types.h"
#include "communication/softap_manager.h"
#include "communication/udp_telemetry_client.h"
#include "config/sensor_config.h"
#include "config/system_config.h"

#include "drivers/bh1750_driver.h"
#include "drivers/bmp280_driver.h"
#include "drivers/ds18b20_driver.h"
#include "drivers/ina219_driver.h"
#include "drivers/lcd1602_driver.h"
#include "drivers/sd_card_driver.h"
#include "services/data_logger_service.h"
#include "services/environment_monitoring_service.h"
#include "services/light_monitoring_service.h"
#include "services/power_monitoring_service.h"
#include "services/temperature_monitoring_service.h"
#include "tasks/communication_task.h"
#include "tasks/i2c_sensor_task.h"
#include "tasks/monitoring_task.h"
#include "tasks/onewire_sensor_task.h"
#include "tasks/spi_sensor_task.h"
#include "tasks/storage_task.h"

namespace {
    SemaphoreHandle_t g_i2c_mutex    = nullptr;
    SemaphoreHandle_t g_spi_mutex    = nullptr;
    SemaphoreHandle_t g_sd_spi_mutex = nullptr;

    SPIClass g_sd_spi(HSPI);

    QueueHandle_t g_i2c_sample_queue     = nullptr;
    QueueHandle_t g_spi_sample_queue     = nullptr;
    QueueHandle_t g_onewire_sample_queue = nullptr;
    QueueHandle_t g_storage_queue        = nullptr;
    QueueHandle_t g_comm_queue           = nullptr;
    QueueHandle_t g_control_queue        = nullptr;

    Ina219Driver*  g_ina219  = nullptr;
    Bh1750Driver*  g_bh1750  = nullptr;
    Lcd1602Driver* g_lcd     = nullptr;
    Bmp280Driver*  g_bmp280  = nullptr;
    Ds18b20Driver* g_ds18b20 = nullptr;
    SdCardDriver*  g_sd_card = nullptr;

    DataLoggerService*            g_data_logger   = nullptr;
    PowerMonitoringService*       g_power_service = nullptr;
    LightMonitoringService*       g_light_service = nullptr;
    TemperatureMonitoringService* g_temp_service  = nullptr;
    EnvironmentMonitoringService* g_env_service   = nullptr;

    SoftApManager*      g_softap_manager = nullptr;
    UdpTelemetryClient* g_udp_client     = nullptr;

    Telemetry::SystemHealthStatus g_health_status{};
    TaskHandleGroup               g_task_handles{};

    I2cSensorTaskContext     g_i2c_sensor_ctx{};
    SpiSensorTaskContext     g_spi_sensor_ctx{};
    OneWireSensorTaskContext g_onewire_sensor_ctx{};
    MonitoringTaskContext    g_monitoring_ctx{};
    StorageTaskContext       g_storage_ctx{};
    CommunicationTaskContext g_comm_ctx{};
} // namespace

bool App::init() {
    Serial.begin(SystemConfig::SERIAL_BAUD_RATE);
    delay(1500);

    Serial.println();
    Serial.println("=== Smart Solar Panel Monitoring System (SoftAP + UDP) ===");

    g_health_status.telemetry_interval_ms.store(SystemConfig::UDP_PUBLISH_INTERVAL_MS);

    // Deassert all SPI CS pins prior to SPI bus initialization
    pinMode(SensorConfig::SD_CS_PIN, OUTPUT);
    digitalWrite(SensorConfig::SD_CS_PIN, HIGH);
    pinMode(SensorConfig::BMP280_CS_PIN, OUTPUT);
    digitalWrite(SensorConfig::BMP280_CS_PIN, HIGH);

    Wire.begin(SensorConfig::I2C_SDA_PIN, SensorConfig::I2C_SCL_PIN, SensorConfig::I2C_FREQ_HZ);
    SPI.begin(SensorConfig::SPI_SCK_PIN, SensorConfig::SPI_MISO_PIN, SensorConfig::SPI_MOSI_PIN, -1);
    g_sd_spi.begin(SensorConfig::SD_SPI_SCK_PIN,
                   SensorConfig::SD_SPI_MISO_PIN,
                   SensorConfig::SD_SPI_MOSI_PIN,
                   -1);

    g_i2c_mutex    = xSemaphoreCreateMutex();
    g_spi_mutex    = xSemaphoreCreateMutex();
    g_sd_spi_mutex = xSemaphoreCreateMutex();
    if (g_i2c_mutex == nullptr || g_spi_mutex == nullptr || g_sd_spi_mutex == nullptr) {
        Serial.println("[App] FATAL: Failed to create bus mutexes");
        return false;
    }

    g_i2c_sample_queue     = xQueueCreate(SystemConfig::I2C_SAMPLE_QUEUE_LENGTH,
                                          sizeof(Telemetry::I2cSensorSample));
    g_spi_sample_queue     = xQueueCreate(SystemConfig::SPI_SAMPLE_QUEUE_LENGTH,
                                          sizeof(Telemetry::SpiSensorSample));
    g_onewire_sample_queue = xQueueCreate(SystemConfig::ONEWIRE_SAMPLE_QUEUE_LENGTH,
                                          sizeof(Telemetry::OneWireSensorSample));
    g_storage_queue        = xQueueCreate(SystemConfig::STORAGE_QUEUE_LENGTH,
                                          sizeof(Telemetry::StorageTelemetry));
    g_comm_queue           = xQueueCreate(SystemConfig::COMM_QUEUE_LENGTH,
                                          sizeof(Telemetry::ProcessedTelemetry));
    g_control_queue        = xQueueCreate(SystemConfig::CONTROL_QUEUE_LENGTH,
                                          sizeof(Telemetry::ControlCommand));
    if (g_i2c_sample_queue == nullptr || g_spi_sample_queue == nullptr ||
        g_onewire_sample_queue == nullptr || g_storage_queue == nullptr ||
        g_comm_queue == nullptr || g_control_queue == nullptr) {
        Serial.println("[App] FATAL: Failed to create FreeRTOS queues");
        return false;
    }

    g_ina219  = new Ina219Driver(Wire, SensorConfig::INA219_I2C_ADDR, g_i2c_mutex);
    g_bh1750  = new Bh1750Driver(Wire, SensorConfig::BH1750_I2C_ADDR, g_i2c_mutex);
    g_lcd     = new Lcd1602Driver(Wire, SensorConfig::LCD_I2C_ADDR,
                                  SensorConfig::LCD_COLS, SensorConfig::LCD_ROWS, g_i2c_mutex);
    g_bmp280  = new Bmp280Driver(SensorConfig::BMP280_CS_PIN, SPI, g_spi_mutex);
    g_ds18b20 = new Ds18b20Driver(SensorConfig::ONEWIRE_DS18B20_PIN,
                                  SensorConfig::DS18B20_RESOLUTION_BITS);
    g_sd_card = new SdCardDriver(SensorConfig::SD_CS_PIN,
                                 g_sd_spi,
                                 SensorConfig::SD_SPI_FREQ_HZ,
                                 g_sd_spi_mutex);

    g_data_logger   = new DataLoggerService(*g_sd_card, SensorConfig::SD_CSV_FILE_PATH);
    g_power_service = new PowerMonitoringService();
    g_light_service = new LightMonitoringService();
    g_temp_service  = new TemperatureMonitoringService();
    g_env_service   = new EnvironmentMonitoringService();

    g_softap_manager = new SoftApManager();
    g_udp_client     = new UdpTelemetryClient();

    // Non-fatal peripheral init: system keeps operating if any single device fails
    Serial.printf("[App] INA219 init   : %s\n", g_ina219->begin() ? "OK" : "FAILED");
    Serial.printf("[App] BH1750 init   : %s\n", g_bh1750->begin() ? "OK" : "FAILED");
    Serial.printf("[App] LCD1602 init  : %s\n", g_lcd->begin() ? "OK" : "FAILED");
    Serial.printf("[App] GY-BMP280 init: %s\n", g_bmp280->begin() ? "OK" : "FAILED");
    Serial.printf("[App] DS18B20 init  : %s\n", g_ds18b20->begin() ? "OK" : "FAILED");

    const bool sd_ok = g_data_logger->begin();
    g_health_status.sd_available.store(sd_ok);
    Serial.printf("[App] MicroSD init  : %s\n", sd_ok ? "OK" : "FAILED");

    const IPAddress ap_ip(SystemConfig::SOFTAP_IP[0],
                          SystemConfig::SOFTAP_IP[1],
                          SystemConfig::SOFTAP_IP[2],
                          SystemConfig::SOFTAP_IP[3]);
    const IPAddress ap_subnet(SystemConfig::SOFTAP_SUBNET[0],
                              SystemConfig::SOFTAP_SUBNET[1],
                              SystemConfig::SOFTAP_SUBNET[2],
                              SystemConfig::SOFTAP_SUBNET[3]);
    const IPAddress udp_target(SystemConfig::UDP_BROADCAST_IP[0],
                               SystemConfig::UDP_BROADCAST_IP[1],
                               SystemConfig::UDP_BROADCAST_IP[2],
                               SystemConfig::UDP_BROADCAST_IP[3]);

    const bool ap_ok = g_softap_manager->begin(SystemConfig::SOFTAP_SSID,
                                               SystemConfig::SOFTAP_PASSWORD,
                                               ap_ip,
                                               ap_subnet,
                                               SystemConfig::SOFTAP_CHANNEL,
                                               SystemConfig::SOFTAP_MAX_CLIENTS);
    g_health_status.ap_active.store(ap_ok);

    const bool udp_ok = ap_ok && g_udp_client->begin(udp_target,
                                                     SystemConfig::UDP_TELEMETRY_PORT,
                                                     SystemConfig::UDP_CONTROL_PORT);
    g_health_status.udp_ready.store(udp_ok);

    if (g_lcd->isReady()) {
        g_lcd->writeLines("Solar Monitor", "SoftAP + UDP");
    }

    g_i2c_sensor_ctx.ina219           = g_ina219;
    g_i2c_sensor_ctx.bh1750           = g_bh1750;
    g_i2c_sensor_ctx.i2c_sample_queue = g_i2c_sample_queue;

    g_spi_sensor_ctx.bmp280           = g_bmp280;
    g_spi_sensor_ctx.spi_sample_queue = g_spi_sample_queue;

    g_onewire_sensor_ctx.ds18b20              = g_ds18b20;
    g_onewire_sensor_ctx.onewire_sample_queue = g_onewire_sample_queue;

    g_monitoring_ctx.i2c_sample_queue     = g_i2c_sample_queue;
    g_monitoring_ctx.spi_sample_queue     = g_spi_sample_queue;
    g_monitoring_ctx.onewire_sample_queue = g_onewire_sample_queue;
    g_monitoring_ctx.storage_queue        = g_storage_queue;
    g_monitoring_ctx.comm_queue           = g_comm_queue;
    g_monitoring_ctx.control_queue        = g_control_queue;
    g_monitoring_ctx.power_service        = g_power_service;
    g_monitoring_ctx.light_service        = g_light_service;
    g_monitoring_ctx.temp_service         = g_temp_service;
    g_monitoring_ctx.env_service          = g_env_service;
    g_monitoring_ctx.lcd                  = g_lcd;
    g_monitoring_ctx.health               = &g_health_status;
    g_monitoring_ctx.task_handles         = &g_task_handles;

    g_storage_ctx.storage_queue = g_storage_queue;
    g_storage_ctx.storage       = g_data_logger;
    g_storage_ctx.health        = &g_health_status;

    g_comm_ctx.comm_queue     = g_comm_queue;
    g_comm_ctx.control_queue  = g_control_queue;
    g_comm_ctx.softap_manager = g_softap_manager;
    g_comm_ctx.udp_client     = g_udp_client;
    g_comm_ctx.health         = &g_health_status;

    BaseType_t res = pdPASS;

    res = xTaskCreatePinnedToCore(
        i2cSensorTaskFunction,
        "I2cSensorTask",
        SystemConfig::I2C_SENSOR_TASK_STACK_BYTES,
        &g_i2c_sensor_ctx,
        SystemConfig::I2C_SENSOR_TASK_PRIORITY,
        &g_task_handles.i2c_sensor_task,
        SystemConfig::I2C_SENSOR_TASK_CORE);
    if (res != pdPASS) {
        Serial.println("[App] FATAL: Failed to create I2cSensorTask");
        return false;
    }

    res = xTaskCreatePinnedToCore(
        spiSensorTaskFunction,
        "SpiSensorTask",
        SystemConfig::SPI_SENSOR_TASK_STACK_BYTES,
        &g_spi_sensor_ctx,
        SystemConfig::SPI_SENSOR_TASK_PRIORITY,
        &g_task_handles.spi_sensor_task,
        SystemConfig::SPI_SENSOR_TASK_CORE);
    if (res != pdPASS) {
        Serial.println("[App] FATAL: Failed to create SpiSensorTask");
        return false;
    }

    res = xTaskCreatePinnedToCore(
        oneWireSensorTaskFunction,
        "OneWireTask",
        SystemConfig::ONEWIRE_SENSOR_TASK_STACK_BYTES,
        &g_onewire_sensor_ctx,
        SystemConfig::ONEWIRE_SENSOR_TASK_PRIORITY,
        &g_task_handles.onewire_sensor_task,
        SystemConfig::ONEWIRE_SENSOR_TASK_CORE);
    if (res != pdPASS) {
        Serial.println("[App] FATAL: Failed to create OneWireTask");
        return false;
    }

    res = xTaskCreatePinnedToCore(
        monitoringTaskFunction,
        "MonitoringTask",
        SystemConfig::MONITORING_TASK_STACK_BYTES,
        &g_monitoring_ctx,
        SystemConfig::MONITORING_TASK_PRIORITY,
        &g_task_handles.monitoring_task,
        SystemConfig::MONITORING_TASK_CORE);
    if (res != pdPASS) {
        Serial.println("[App] FATAL: Failed to create MonitoringTask");
        return false;
    }

    res = xTaskCreatePinnedToCore(
        storageTaskFunction,
        "StorageTask",
        SystemConfig::STORAGE_TASK_STACK_BYTES,
        &g_storage_ctx,
        SystemConfig::STORAGE_TASK_PRIORITY,
        &g_task_handles.storage_task,
        SystemConfig::STORAGE_TASK_CORE);
    if (res != pdPASS) {
        Serial.println("[App] FATAL: Failed to create StorageTask");
        return false;
    }

    res = xTaskCreatePinnedToCore(
        communicationTaskFunction,
        "CommTask",
        SystemConfig::COMM_TASK_STACK_BYTES,
        &g_comm_ctx,
        SystemConfig::COMM_TASK_PRIORITY,
        &g_task_handles.comm_task,
        SystemConfig::COMM_TASK_CORE);
    if (res != pdPASS) {
        Serial.println("[App] FATAL: Failed to create CommTask");
        return false;
    }

    Serial.println("[App] All FreeRTOS tasks started successfully");
    return true;
}

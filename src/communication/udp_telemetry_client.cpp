#include "communication/udp_telemetry_client.h"

#include <Arduino.h>
#include <ArduinoJson.h>
#include <math.h>
#include <string.h>

#include "config/system_config.h"

namespace {
    double roundTo(double value, uint8_t decimals) {
        const double factor = pow(10.0, decimals);
        return round(value * factor) / factor;
    }
} // namespace

bool UdpTelemetryClient::begin(const IPAddress& target_ip,
                               uint16_t telemetry_port,
                               uint16_t control_port) {
    target_ip_      = target_ip;
    telemetry_port_ = telemetry_port;
    control_port_   = control_port;

    if (udp_.begin(control_port_) == 0) {
        Serial.printf("[UDP] Failed to bind control port %u\n", control_port_);
        ready_ = false;
        return false;
    }

    ready_ = true;
    Serial.printf("[UDP] Ready: telemetry -> %s:%u | control <- port %u\n",
                  target_ip_.toString().c_str(),
                  telemetry_port_,
                  control_port_);
    return true;
}

bool UdpTelemetryClient::sendTelemetry(const Telemetry::ProcessedTelemetry& telemetry) {
    if (!ready_) {
        return false;
    }

    JsonDocument doc;
    doc["type"] = "telemetry";

    if (telemetry.power_valid) {
        doc["voltage"] = roundTo(telemetry.voltage_v, 3);
        doc["current"] = roundTo(telemetry.current_a, 4);
        doc["power"]   = roundTo(telemetry.power_w, 3);
    } else {
        doc["voltage"] = nullptr;
        doc["current"] = nullptr;
        doc["power"]   = nullptr;
    }

    doc["energy"] = roundTo(telemetry.energy_wh, 6);

    if (telemetry.temp_valid) {
        doc["temperature"] = roundTo(telemetry.temperature_c, 2);
    } else {
        doc["temperature"] = nullptr;
    }

    if (telemetry.ambient_valid) {
        doc["ambient_temperature"] = roundTo(telemetry.ambient_temp_c, 2);
    } else {
        doc["ambient_temperature"] = nullptr;
    }

    if (telemetry.pressure_valid) {
        doc["pressure"] = roundTo(telemetry.pressure_hpa, 2);
    } else {
        doc["pressure"] = nullptr;
    }

    if (telemetry.light_valid) {
        doc["light_intensity"] = roundTo(telemetry.light_lux, 1);
    } else {
        doc["light_intensity"] = nullptr;
    }

    doc["lcd_backlight"]         = telemetry.lcd_backlight;
    doc["sd_logging"]            = telemetry.sd_logging;
    doc["telemetry_interval_ms"] = telemetry.telemetry_interval_ms;
    doc["ap_clients"]            = telemetry.ap_clients;
    doc["time_synced"]           = telemetry.time_synced;

    const size_t expected_len = measureJson(doc);
    if (expected_len == 0 || expected_len >= SystemConfig::UDP_JSON_BUFFER_SIZE) {
        return false;
    }

    if (udp_.beginPacket(target_ip_, telemetry_port_) != 1) {
        return false;
    }
    const size_t written = serializeJson(doc, udp_);
    const bool packet_sent = udp_.endPacket() == 1;
    return written == expected_len && packet_sent;
}

bool UdpTelemetryClient::receiveCommand(Telemetry::ControlCommand& cmd_out) {
    if (!ready_) {
        return false;
    }

    const int packet_size = udp_.parsePacket();
    if (packet_size <= 0) {
        return false;
    }

    last_sender_ip_  = udp_.remoteIP();
    has_last_sender_ = true;

    char buf[SystemConfig::UDP_JSON_BUFFER_SIZE];
    const int to_read = (packet_size < static_cast<int>(sizeof(buf) - 1))
                            ? packet_size
                            : static_cast<int>(sizeof(buf) - 1);
    const int bytes_read = udp_.read(buf, to_read);
    if (bytes_read <= 0) {
        return false;
    }
    buf[bytes_read] = '\0';

    // Flush any remaining bytes if packet exceeded buffer
    while (udp_.available() > 0) {
        udp_.read();
    }

    JsonDocument doc;
    const DeserializationError err = deserializeJson(doc, buf);
    if (err) {
        Serial.printf("[UDP] Invalid command JSON: %s\n", err.c_str());
        sendAck("invalid_json", false, err.c_str());
        return false;
    }

    const char* cmd = doc["cmd"] | "";

    if (strcmp(cmd, "lcd_backlight") == 0 || doc["lcd_backlight"].is<bool>()) {
        const bool val = doc["value"].is<bool>()
                             ? doc["value"].as<bool>()
                             : doc["lcd_backlight"].as<bool>();
        cmd_out.type     = Telemetry::ControlCommandType::SET_LCD_BACKLIGHT;
        cmd_out.bool_val = val;
        sendAck("lcd_backlight", true, val ? "ON" : "OFF");
        return true;
    }

    if (strcmp(cmd, "reset_energy") == 0 || doc["reset_energy"].as<bool>()) {
        cmd_out.type     = Telemetry::ControlCommandType::RESET_ENERGY;
        cmd_out.bool_val = true;
        sendAck("reset_energy", true, "0 Wh");
        return true;
    }

    if (strcmp(cmd, "sd_logging") == 0 || doc["sd_logging"].is<bool>()) {
        const bool val = doc["value"].is<bool>()
                             ? doc["value"].as<bool>()
                             : doc["sd_logging"].as<bool>();
        cmd_out.type     = Telemetry::ControlCommandType::SET_SD_LOGGING;
        cmd_out.bool_val = val;
        sendAck("sd_logging", true, val ? "ON" : "PAUSED");
        return true;
    }

    if (strcmp(cmd, "set_interval") == 0 || doc["telemetry_interval_ms"].is<uint32_t>()) {
        uint32_t interval_ms = doc["value"].is<uint32_t>()
                                   ? doc["value"].as<uint32_t>()
                                   : doc["telemetry_interval_ms"].as<uint32_t>();
        if (interval_ms < SystemConfig::UDP_MIN_PUBLISH_INTERVAL_MS) {
            interval_ms = SystemConfig::UDP_MIN_PUBLISH_INTERVAL_MS;
        } else if (interval_ms > SystemConfig::UDP_MAX_PUBLISH_INTERVAL_MS) {
            interval_ms = SystemConfig::UDP_MAX_PUBLISH_INTERVAL_MS;
        }
        cmd_out.type       = Telemetry::ControlCommandType::SET_TELEMETRY_INTERVAL;
        cmd_out.uint32_val = interval_ms;
        char detail[24];
        snprintf(detail, sizeof(detail), "%lu ms", static_cast<unsigned long>(interval_ms));
        sendAck("set_interval", true, detail);
        return true;
    }

    if (strcmp(cmd, "sync_time") == 0 || doc["epoch"].is<int64_t>()) {
        const int64_t epoch_sec = doc["epoch"].as<int64_t>();
        if (epoch_sec < 1700000000LL) {
            sendAck("sync_time", false, "invalid epoch");
            return false;
        }
        cmd_out.type      = Telemetry::ControlCommandType::SYNC_TIME;
        cmd_out.int64_val = epoch_sec;
        sendAck("sync_time", true, "RTC synced");
        return true;
    }

    sendAck("unknown", false, cmd[0] != '\0' ? cmd : "missing cmd");
    return false;
}

bool UdpTelemetryClient::sendAck(const char* cmd_name, bool ok, const char* detail) {
    if (!ready_) {
        return false;
    }

    JsonDocument doc;
    doc["type"] = "ack";
    doc["cmd"]  = cmd_name;
    doc["ok"]   = ok;
    if (detail != nullptr && detail[0] != '\0') {
        doc["detail"] = detail;
    }

    constexpr size_t ACK_PAYLOAD_LIMIT = 256;
    const size_t expected_len = measureJson(doc);
    if (expected_len == 0 || expected_len >= ACK_PAYLOAD_LIMIT) {
        return false;
    }

    const IPAddress dest = has_last_sender_ ? last_sender_ip_ : target_ip_;
    if (udp_.beginPacket(dest, telemetry_port_) != 1) {
        return false;
    }
    const size_t written = serializeJson(doc, udp_);
    const bool packet_sent = udp_.endPacket() == 1;
    return written == expected_len && packet_sent;
}

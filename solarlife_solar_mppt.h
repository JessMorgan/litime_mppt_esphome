#pragma once
#include <vector>
#include <cstdint>
#include <map>

using namespace std;

// CRC16 implementation for SolarLife protocol
uint16_t crc16(const uint8_t* data, size_t length) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < length; i++) {
    crc ^= data[i];
    for (int j = 0; j < 8; j++) {
      if (crc & 1) {
        crc = (crc >> 1) ^ 0xA001;
      } else {
        crc = crc >> 1;
      }
    }
  }
  return crc;
}

// Variable definition structure
struct Variable {
  uint16_t address;
  bool is_32_bit;
  bool is_signed;
  uint16_t multiplier;  // 0 means no multiplier
  const char* name;
};

// Helper function to extract uint16 from buffer in big-endian format
uint16_t get_uint16(const vector<uint8_t>& buffer, size_t offset) {
  if (offset + 1 >= buffer.size()) return 0;
  return ((uint16_t)buffer[offset] << 8) | buffer[offset + 1];
}

// Helper function to extract int16 from buffer in big-endian format
int16_t get_int16(const vector<uint8_t>& buffer, size_t offset) {
  return (int16_t)get_uint16(buffer, offset);
}

// Helper function to extract uint32 from buffer in big-endian format
uint32_t get_uint32(const vector<uint8_t>& buffer, size_t offset) {
  if (offset + 3 >= buffer.size()) return 0;
  return ((uint32_t)buffer[offset] << 24) | 
         ((uint32_t)buffer[offset + 1] << 16) |
         ((uint32_t)buffer[offset + 2] << 8) |
         buffer[offset + 3];
}

// Helper function to extract int32 from buffer in big-endian format
int32_t get_int32(const vector<uint8_t>& buffer, size_t offset) {
  return (int32_t)get_uint32(buffer, offset);
}

void HandleResponseData(const vector<uint8_t>& data) {
  if (data.size() < 7) {
    if (data.size() >= 2) {
      ESP_LOGW("mppt", "Response too short: %d bytes", data.size());
    }
    return;
  }

  // Validate CRC (last 2 bytes)
  uint16_t expected_crc = get_uint16(data, data.size() - 2);
  uint16_t calculated_crc = crc16(data.data(), data.size() - 2);
  
  if (expected_crc != calculated_crc) {
    ESP_LOGW("mppt", "CRC mismatch: expected 0x%04X, got 0x%04X", expected_crc, calculated_crc);
    return;
  }

  uint8_t device_id = data[0];
  uint8_t function_code = data[1];
  
  // For read responses (function codes 0x03 and 0x04), format is:
  // [device_id][func_code][byte_count][data...][crc_hi][crc_lo]
  if (function_code == 0x03 || function_code == 0x04) {
    if (data.size() < 5) {
      ESP_LOGW("mppt", "Invalid read response format");
      return;
    }
    
    uint8_t byte_count = data[2];
    if (data.size() != byte_count + 5) {  // header(3) + data + crc(2)
      ESP_LOGW("mppt", "Data size mismatch: expected %d, got %lu", 
               byte_count + 5, data.size());
      return;
    }

    // Parse status register data (starting address 0x3030, count 41)
    // This includes battery, load, and solar panel information
    size_t offset = 3;  // Skip device_id, function_code, byte_count
    
    // Battery data
    // 0x3046: Battery voltage (multiplier: 100)
    if (offset + 1 < data.size()) {
      float battery_voltage = get_uint16(data, offset) / 100.0f;
      id(battery_voltage).publish_state(battery_voltage);
      offset += 2;
    }
    
    // 0x3047: Battery current (signed, multiplier: 100)
    if (offset + 1 < data.size()) {
      float battery_current = get_int16(data, offset) / 100.0f;
      id(battery_current).publish_state(battery_current);
      offset += 2;
    }
    
    // 0x3048-0x3049: Battery power (32-bit, multiplier: 100)
    if (offset + 3 < data.size()) {
      float battery_power = get_int32(data, offset) / 100.0f;
      id(battery_power).publish_state(battery_power);
      offset += 4;
    }
    
    // 0x304A: Load voltage (multiplier: 100)
    if (offset + 1 < data.size()) {
      float load_voltage = get_uint16(data, offset) / 100.0f;
      id(load_voltage).publish_state(load_voltage);
      offset += 2;
    }
    
    // 0x304B: Load current (multiplier: 100)
    if (offset + 1 < data.size()) {
      float load_current = get_uint16(data, offset) / 100.0f;
      id(load_current).publish_state(load_current);
      offset += 2;
    }
    
    // 0x304C-0x304D: Load power (32-bit, multiplier: 100)
    if (offset + 3 < data.size()) {
      float load_power = get_uint32(data, offset) / 100.0f;
      id(load_power).publish_state(load_power);
      offset += 4;
    }
    
    // Skip to solar panel data
    // 0x304E: Solar panel voltage
    if (offset + 1 < data.size()) {
      float pv_voltage = get_uint16(data, offset) / 100.0f;
      id(pv_voltage).publish_state(pv_voltage);
      offset += 2;
    }
    
    // 0x304F: Solar panel current
    if (offset + 1 < data.size()) {
      float pv_current = get_uint16(data, offset) / 100.0f;
      id(pv_current).publish_state(pv_current);
      offset += 2;
    }
    
    // 0x3050-0x3051: Solar panel power (32-bit, multiplier: 100)
    if (offset + 3 < data.size()) {
      float pv_power = get_uint32(data, offset) / 100.0f;
      id(pv_power).publish_state(pv_power);
      offset += 4;
    }
    
    // 0x3052: Daily solar panel energy (multiplier: 100)
    if (offset + 1 < data.size()) {
      float daily_energy = get_uint16(data, offset) / 100.0f;
      id(daily_energy).publish_state(daily_energy);
      offset += 2;
    }
    
    // 0x3053-0x3054: Total solar panel energy (32-bit, multiplier: 100)
    if (offset + 3 < data.size()) {
      float total_energy = get_uint32(data, offset) / 100.0f;
      id(total_energy).publish_state(total_energy);
      offset += 4;
    }
    
    // 0x3055: Daily load energy (multiplier: 100)
    if (offset + 1 < data.size()) {
      float load_daily_energy = get_uint16(data, offset) / 100.0f;
      id(load_daily_energy).publish_state(load_daily_energy);
      offset += 2;
    }
    
    // 0x3056-0x3057: Total load energy (32-bit, multiplier: 100)
    if (offset + 3 < data.size()) {
      float load_total_energy = get_uint32(data, offset) / 100.0f;
      id(load_total_energy).publish_state(load_total_energy);
      offset += 4;
    }
    
    // Temperature data (around 0x3036)
    // 0x3037: Device built-in temperature (multiplier: 100)
    if (offset + 1 < data.size()) {
      float controller_temp = get_int16(data, offset) / 100.0f;
      id(controller_temp).publish_state(controller_temp);
      offset += 2;
    }
    
    // Battery percentage (0x3045)
    if (offset + 1 < data.size()) {
      uint16_t battery_percent = get_uint16(data, offset);
      id(battery_percentage).publish_state(battery_percent);
      offset += 2;
    }
    
    // Running days (0x3031)
    if (offset + 1 < data.size()) {
      uint16_t running_days = get_uint16(data, offset);
      id(running_days).publish_state(running_days);
      offset += 2;
    }

    ESP_LOGI("mppt", "Data parsed successfully");
  }
}

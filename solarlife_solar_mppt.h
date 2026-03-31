#pragma once
#include <vector>
#include <cstdint>
#include <map>

using namespace std;

// Global buffer to accumulate BLE notification chunks
static vector<uint8_t> ble_buffer;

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

// Data structure to hold parsed MPPT values
struct MpptData {
  float battery_voltage = 0.0f;
  float battery_current = 0.0f;
  float battery_power = 0.0f;
  float load_voltage = 0.0f;
  float load_current = 0.0f;
  float load_power = 0.0f;
  float pv_voltage = 0.0f;
  float pv_current = 0.0f;
  float pv_power = 0.0f;
  float daily_energy = 0.0f;
  float total_energy = 0.0f;
  float load_daily_energy = 0.0f;
  float load_total_energy = 0.0f;
  float controller_temp = 0.0f;
  uint16_t battery_percentage = 0;
  uint16_t running_days = 0;
  bool valid = false;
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

// Check if we have a complete MODBUS response message in the buffer
bool is_complete_message(const vector<uint8_t>& buffer) {
  if (buffer.size() < 5) {
    return false;  // Too short for any valid message
  }
  
  uint8_t function_code = buffer[1];
  
  // For read responses (0x03, 0x04): [device_id][func_code][byte_count][data...][crc_hi][crc_lo]
  if (function_code == 0x03 || function_code == 0x04) {
    if (buffer.size() < 4) return false;
    uint8_t byte_count = buffer[2];
    uint8_t expected_total = byte_count + 5;  // header(3) + data + crc(2)
    return buffer.size() >= expected_total;
  }
  
  // For write responses (0x05, 0x06, 0x10): [device_id][func_code][...][crc_hi][crc_lo]
  // These are typically 8 bytes for single register writes
  if (function_code == 0x05 || function_code == 0x06) {
    return buffer.size() >= 8;
  }
  
  return false;
}

// Forward declaration
MpptData ParseResponseData(const vector<uint8_t>& data);

// Process buffered data and extract complete messages
MpptData ProcessBufferedData(const vector<uint8_t>& chunk) {
  MpptData result;
  result.valid = false;
  
  // Append new chunk to buffer
  ble_buffer.insert(ble_buffer.end(), chunk.begin(), chunk.end());
  
  ESP_LOGD("mppt_buffer", "Buffer size now: %d bytes", ble_buffer.size());
  
  // Check if we have a complete message
  if (!is_complete_message(ble_buffer)) {
    ESP_LOGD("mppt_buffer", "Waiting for more data...");
    return result;  // Not yet complete
  }
  
  // Extract the complete message
  uint8_t function_code = ble_buffer[1];
  uint8_t expected_size = 0;
  
  if (function_code == 0x03 || function_code == 0x04) {
    uint8_t byte_count = ble_buffer[2];
    expected_size = byte_count + 5;
  } else {
    expected_size = 8;  // Default for write responses
  }
  
  // Create a vector with just the complete message
  vector<uint8_t> complete_message(ble_buffer.begin(), 
                                    ble_buffer.begin() + expected_size);
  
  // Remove the processed message from the buffer
  ble_buffer.erase(ble_buffer.begin(), ble_buffer.begin() + expected_size);
  
  ESP_LOGI("mppt_buffer", "Processing complete message (%d bytes), remaining in buffer: %d", 
           complete_message.size(), ble_buffer.size());
  
  // Parse the complete message
  result = ParseResponseData(complete_message);
  
  return result;
}

MpptData ParseResponseData(const vector<uint8_t>& data) {
  MpptData result;
  
  if (data.size() < 7) {
    return result;  // Invalid: too short
  }

  // Validate CRC (last 2 bytes)
  uint16_t expected_crc = get_uint16(data, data.size() - 2);
  uint16_t calculated_crc = crc16(data.data(), data.size() - 2);
  
  if (expected_crc != calculated_crc) {
    return result;  // Invalid: CRC mismatch
  }

  uint8_t device_id = data[0];
  uint8_t function_code = data[1];
  
  // For read responses (function codes 0x03 and 0x04), format is:
  // [device_id][func_code][byte_count][data...][crc_hi][crc_lo]
  if (function_code == 0x03 || function_code == 0x04) {
    if (data.size() < 5) {
      return result;  // Invalid: too short for read response
    }
    
    uint8_t byte_count = data[2];
    if (data.size() != byte_count + 5) {  // header(3) + data + crc(2)
      return result;  // Invalid: data size mismatch
    }

    // Parse status register data (starting address 0x3030, count 41)
    size_t offset = 3;  // Skip device_id, function_code, byte_count
    
    // Battery data
    // 0x3046: Battery voltage (multiplier: 100)
    if (offset + 1 < data.size()) {
      result.battery_voltage = get_uint16(data, offset) / 100.0f;
      offset += 2;
    }
    
    // 0x3047: Battery current (signed, multiplier: 100)
    if (offset + 1 < data.size()) {
      result.battery_current = get_int16(data, offset) / 100.0f;
      offset += 2;
    }
    
    // 0x3048-0x3049: Battery power (32-bit, multiplier: 100)
    if (offset + 3 < data.size()) {
      result.battery_power = get_int32(data, offset) / 100.0f;
      offset += 4;
    }
    
    // 0x304A: Load voltage (multiplier: 100)
    if (offset + 1 < data.size()) {
      result.load_voltage = get_uint16(data, offset) / 100.0f;
      offset += 2;
    }
    
    // 0x304B: Load current (multiplier: 100)
    if (offset + 1 < data.size()) {
      result.load_current = get_uint16(data, offset) / 100.0f;
      offset += 2;
    }
    
    // 0x304C-0x304D: Load power (32-bit, multiplier: 100)
    if (offset + 3 < data.size()) {
      result.load_power = get_uint32(data, offset) / 100.0f;
      offset += 4;
    }
    
    // Skip to solar panel data
    // 0x304E: Solar panel voltage
    if (offset + 1 < data.size()) {
      result.pv_voltage = get_uint16(data, offset) / 100.0f;
      offset += 2;
    }
    
    // 0x304F: Solar panel current
    if (offset + 1 < data.size()) {
      result.pv_current = get_uint16(data, offset) / 100.0f;
      offset += 2;
    }
    
    // 0x3050-0x3051: Solar panel power (32-bit, multiplier: 100)
    if (offset + 3 < data.size()) {
      result.pv_power = get_uint32(data, offset) / 100.0f;
      offset += 4;
    }
    
    // 0x3052: Daily solar panel energy (multiplier: 100)
    if (offset + 1 < data.size()) {
      result.daily_energy = get_uint16(data, offset) / 100.0f;
      offset += 2;
    }
    
    // 0x3053-0x3054: Total solar panel energy (32-bit, multiplier: 100)
    if (offset + 3 < data.size()) {
      result.total_energy = get_uint32(data, offset) / 100.0f;
      offset += 4;
    }
    
    // 0x3055: Daily load energy (multiplier: 100)
    if (offset + 1 < data.size()) {
      result.load_daily_energy = get_uint16(data, offset) / 100.0f;
      offset += 2;
    }
    
    // 0x3056-0x3057: Total load energy (32-bit, multiplier: 100)
    if (offset + 3 < data.size()) {
      result.load_total_energy = get_uint32(data, offset) / 100.0f;
      offset += 4;
    }
    
    // Temperature data (around 0x3036)
    // 0x3037: Device built-in temperature (multiplier: 100)
    if (offset + 1 < data.size()) {
      result.controller_temp = get_int16(data, offset) / 100.0f;
      offset += 2;
    }
    
    // Battery percentage (0x3045)
    if (offset + 1 < data.size()) {
      result.battery_percentage = get_uint16(data, offset);
      offset += 2;
    }
    
    // Running days (0x3031)
    if (offset + 1 < data.size()) {
      result.running_days = get_uint16(data, offset);
      offset += 2;
    }

    result.valid = true;
  }
  
  return result;
}

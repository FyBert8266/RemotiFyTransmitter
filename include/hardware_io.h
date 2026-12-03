/**
 * @file hardware_io.h
 * @version 1.1.0
 * @brief Header-Datei fuer Hardware-Abstraktion mit optimiertem Sensor-Caching (v1.1.0).
 * @Version_info v1.1.0: Ergaenzung von update_hardware_cache zur Entlastung des I2C-Busses und Steigerung der Loop-Performance.
 */

#ifndef HARDWARE_IO_H
#define HARDWARE_IO_H

#include <Arduino.h>
#include <Adafruit_ADS1X15.h>
#include <Adafruit_MCP23X17.h>
#include "Adafruit_MAX1704X.h"
#include "config_types.h"

// CYD Standard-Pins für I2C
#define I2C_SDA_PIN 32
#define I2C_SCL_PIN 25

// Backlight / PWM Display-Helligkeit (IO27)
#define BACKLIGHT_PIN 27
#define BACKLIGHT_FREQ 5000
#define BACKLIGHT_RES_BITS 8

// Struktur für die Hardware-Eingabeelemente
struct HardwareInputDef {
  uint8_t id;          // Eindeutige ID
  char label[16];      // Bezeichnung
  uint8_t i2cAddress;  // I2C Adresse
  uint8_t channel;     // ADS-Kanal oder Seesaw-GPIO-Pin
};

#define NUM_ANALOG_AXES 8
#define NUM_HARDWARE_INPUTS 29

enum : uint8_t {
  HARDWARE_INPUT_ANO1_ENCODER = 14,
  HARDWARE_INPUT_ANO2_ENCODER = 20,
  MCP23017_I2C_ADDRESS = 0x20,
  MCP_PIN_A0 = 0,
  MCP_PIN_A1 = 1,
  MCP_PIN_A2 = 2,
  MCP_PIN_A3 = 3,
  MCP_PIN_A4 = 4,
  MCP_PIN_A5 = 5,
  MCP_PIN_A6 = 6,
  MCP_PIN_A7 = 7,
  MCP_PIN_B0 = 8,
  MCP_PIN_B1 = 9,
  MCP_PIN_B2 = 10,
  MCP_PIN_B3 = 11
};

// Externe Deklarationen
extern const HardwareInputDef AVAILABLE_HARDWARE_INPUTS[NUM_HARDWARE_INPUTS];
extern SystemCalibrationConfig sysCalibration;

extern Adafruit_MCP23X17 mcp;
extern Adafruit_MAX17048 maxlipo;

// Funktionsprototypen
void init_hardware_io(void);
void init_hardware_extensions(void);
void update_hardware_cache(void); // NEU: Asynchroner Cache-Update
int16_t read_hardware_raw(uint8_t hw_id);
int8_t get_rotary_encoder_index(uint8_t hw_id);
int32_t consume_hardware_encoder_delta(uint8_t hw_id);
uint8_t get_hardware_input_id_for_option(uint8_t option_index);
uint8_t get_hardware_input_option_for_id(uint8_t hw_id);
const char* get_hardware_label(uint8_t hw_id);
int8_t get_analog_axis_index(uint8_t hw_id);
uint8_t get_analog_axis_hardware_id(uint8_t axis_index);

// Kalibrierungs-Funktionen
void init_calibration(void);
bool save_calibration(void);
bool load_calibration(void);
void reset_calibration_to_default(void);
uint16_t read_hardware_calibrated_pwm(uint8_t hw_id, int16_t raw_val, uint8_t deadband_pct);
int16_t read_hardware_calibrated_percent(uint8_t hw_id, int16_t raw_val, uint8_t deadband_pct);

// MCP23017 digitale I/O Wrapper
void mcp_pin_mode(uint8_t pin, uint8_t mode);
void mcp_digital_write(uint8_t pin, uint8_t val);
bool mcp_digital_read(uint8_t pin);

// MAX17048 Batterie-Metriken
float get_battery_voltage(void);
float get_battery_percentage(void);
// Reads the MAX17048 charge rate through the shared, serialized I2C bus.
float get_battery_charge_rate(void);
uint32_t get_uptime_seconds(void);
uint32_t get_estimated_remaining_seconds(void);
bool is_battery_charging(void);
uint32_t get_estimated_charging_seconds(void);

// Backlight / PWM Display-Helligkeit
void init_backlight(void);
void set_display_brightness(uint8_t percent);

#endif  // HARDWARE_IO_H
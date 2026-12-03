/**
 * @file hardware_io.cpp
 * @version 1.1.1
 * @brief Implementierung der Hardware-Abstraktion mit I2C-Caching und SerialInterface (v1.1.1).
 * @Version_info v1.1.1: Ersetzung von #define DEBUG durch das dynamische SerialInterface.
 */

#include "hardware_io.h"
#include "SerialInterface.h"
#include <Adafruit_ADS1X15.h>
#include <Adafruit_seesaw.h>
#include <Arduino.h>
#include <Wire.h>
#include "LittleFS.h"
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

SystemCalibrationConfig sysCalibration;

struct __attribute__((packed)) LegacySystemCalibrationConfig {
  uint32_t magicMarker;
  AnalogCalibration axes[4];
  uint8_t displayBrightness;
  uint8_t autoDimEnabled;
  char senderName[16];
};

const HardwareInputDef AVAILABLE_HARDWARE_INPUTS[NUM_HARDWARE_INPUTS] = {
  { 0, "Kein Geber", 0x00, 0 },
  { 1, "Joystick L1 X", 0x48, 0 },
  { 2, "Joystick L1 Y", 0x48, 1 },
  { 3, "Joystick R1 X", 0x49, 0 },
  { 4, "Joystick R1 Y", 0x49, 1 },
  { 9, "Joystick L2 X", 0x48, 2 },
  { 10, "Joystick L2 Y", 0x48, 3 },
  { 11, "Joystick R2 X", 0x49, 2 },
  { 12, "Joystick R2 Y", 0x49, 3 },
  { 21, "Joystick L1 B", MCP23017_I2C_ADDRESS, MCP_PIN_A0 },
  { 22, "Joystick R1 B", MCP23017_I2C_ADDRESS, MCP_PIN_A1 },
  { 23, "Joystick L2 B", MCP23017_I2C_ADDRESS, MCP_PIN_A2 },
  { 24, "Joystick R2 B", MCP23017_I2C_ADDRESS, MCP_PIN_A3 },
  { 5, "ANO L Auf", 0x4A, 2 },
  { 6, "ANO L Links", 0x4A, 3 },
  { 7, "ANO L Ab", 0x4A, 4 },
  { 8, "ANO L Rechts", 0x4A, 5 },
  { 13, "ANO L Mitte", 0x4A, 1 },
  { HARDWARE_INPUT_ANO1_ENCODER, "ANO L Encoder", 0x4A, 0 },
  { 15, "ANO R Auf", 0x4B, 2 },
  { 16, "ANO R Links", 0x4B, 3 },
  { 17, "ANO R Ab", 0x4B, 4 },
  { 18, "ANO R Rechts", 0x4B, 5 },
  { 19, "ANO R Mitte", 0x4B, 1 },
  { HARDWARE_INPUT_ANO2_ENCODER, "ANO R Encoder", 0x4B, 0 },
  { 25, "MCP Taster 1", MCP23017_I2C_ADDRESS, MCP_PIN_A4 },
  { 26, "MCP Taster 2", MCP23017_I2C_ADDRESS, MCP_PIN_A5 },
  { 27, "MCP Taster 3", MCP23017_I2C_ADDRESS, MCP_PIN_A6 },
  { 28, "MCP Taster 4", MCP23017_I2C_ADDRESS, MCP_PIN_A7 }
};

Adafruit_ADS1115 ads1;
Adafruit_ADS1115 ads2;
static const uint8_t ANO_ENCODER_COUNT = 2;
static const uint8_t ANO_ENCODER_ADDRESSES[ANO_ENCODER_COUNT] = { 0x4A, 0x4B };
static const uint8_t ANO_BUTTON_MASK = 0x3E;
static const uint16_t ANO_PRODUCT_ID = 5740;
static Adafruit_seesaw ano_encoders[ANO_ENCODER_COUNT] = {
  Adafruit_seesaw(&Wire), Adafruit_seesaw(&Wire)
};
static bool ano_encoder_available[ANO_ENCODER_COUNT] = { false, false };
static uint8_t cached_ano_buttons[ANO_ENCODER_COUNT] = {
  ANO_BUTTON_MASK, ANO_BUTTON_MASK
};
static int32_t pending_ano_encoder_delta[ANO_ENCODER_COUNT] = { 0, 0 };
static const uint8_t ENCODER_POLL_INTERVAL_MS = 10;

// Interner Cache fuer die analogen Achsen zur Entlastung des I2C-Busses
static int16_t cached_raw_axes[NUM_ANALOG_AXES] = {
  8759, 8759, 8759, 8759, 8759, 8759, 8759, 8759
};
static uint8_t current_cache_channel = 0;
static bool ads1_available = false;
static bool ads2_available = false;
static bool mcp_available = false;
static bool maxlipo_available = false;
static uint8_t cached_mcp_port_a = 0xFF;
static const uint8_t CACHE_UPDATE_INTERVAL_MS = 2;
static const uint8_t MCP_CACHE_UPDATE_INTERVAL_MS = 10;
static SemaphoreHandle_t i2c_mutex = NULL;

static bool lock_i2c_bus(void) {
  return i2c_mutex != NULL &&
         xSemaphoreTake(i2c_mutex, portMAX_DELAY) == pdTRUE;
}

static void unlock_i2c_bus(void) {
  xSemaphoreGive(i2c_mutex);
}

static const HardwareInputDef* find_hardware_input(uint8_t hw_id) {
  for (uint8_t i = 0; i < NUM_HARDWARE_INPUTS; i++) {
    if (AVAILABLE_HARDWARE_INPUTS[i].id == hw_id) {
      return &AVAILABLE_HARDWARE_INPUTS[i];
    }
  }
  return NULL;
}

static int8_t get_ano_encoder_index(uint8_t hw_id) {
  if (hw_id == HARDWARE_INPUT_ANO1_ENCODER) return 0;
  if (hw_id == HARDWARE_INPUT_ANO2_ENCODER) return 1;
  return -1;
}

int8_t get_analog_axis_index(uint8_t hw_id) {
  if (hw_id >= 1 && hw_id <= 4) {
    return (int8_t)(hw_id - 1);
  }
  if (hw_id >= 9 && hw_id <= 12) {
    return (int8_t)(hw_id - 5);
  }
  return -1;
}

uint8_t get_analog_axis_hardware_id(uint8_t axis_index) {
  static const uint8_t analog_hardware_ids[NUM_ANALOG_AXES] = {
    1, 2, 3, 4, 9, 10, 11, 12
  };
  return axis_index < NUM_ANALOG_AXES ? analog_hardware_ids[axis_index] : 0;
}

/**
 * @brief Initialisiert den I2C-Bus (400 kHz) und den ADS1115.
 */
void init_hardware_io(void) {
  i2c_mutex = xSemaphoreCreateMutex();
  if (i2c_mutex == NULL) {
    SerialInterface::printError("[HW][ERROR] I2C-Mutex konnte nicht erstellt werden.");
    return;
  }

  pinMode(I2C_SDA_PIN, INPUT_PULLUP);
  pinMode(I2C_SCL_PIN, INPUT_PULLUP);
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, 400000);  // 400 kHz I2C-Takt (Fast Mode)
  Wire.setTimeOut(2);                           // 2 ms Timeout

  if (!lock_i2c_bus()) {
    SerialInterface::printError("[HW][ERROR] I2C-Bus konnte nicht gesperrt werden.");
    return;
  }

  ads1_available = ads1.begin(0x48, &Wire);
  if (!ads1_available) {
    SerialInterface::printError("[HW][ERROR] ADS1115 (0x48) nicht gefunden!");
  } else {
    ads1.setGain(GAIN_TWOTHIRDS);
    ads1.setDataRate(RATE_ADS1115_860SPS); // Maximale Konvertierungsgeschwindigkeit 860SPS. Alternativ 475 SPS oder 330 SPS, 128SPS
    SerialInterface::printDebug(SerialInterface::Module::Hardware,
                                "ADS1115 (0x48) erfolgreich gestartet.");
  }
  ads2_available = ads2.begin(0x49, &Wire);
  if (!ads2_available) {
    SerialInterface::printError("[HW][ERROR] ADS1115 (0x49) nicht gefunden!");
  } else {
    ads2.setGain(GAIN_TWOTHIRDS);
    ads2.setDataRate(RATE_ADS1115_860SPS); // Maximale Konvertierungsgeschwindigkeit 860SPS. Alternativ 475 SPS oder 330 SPS, 128SPS
    SerialInterface::printDebug(SerialInterface::Module::Hardware,
                                "ADS1115 (0x49) erfolgreich gestartet.");
  }

  for (uint8_t i = 0; i < ANO_ENCODER_COUNT; i++) {
    if (!ano_encoders[i].begin(ANO_ENCODER_ADDRESSES[i])) {
      SerialInterface::printError("[HW][ERROR] ANO-Encoder an I2C-Adresse 0x%02X nicht gefunden!",
                                  ANO_ENCODER_ADDRESSES[i]);
      continue;
    }

    uint16_t product_id = static_cast<uint16_t>(ano_encoders[i].getVersion() >> 16);
    if (product_id != ANO_PRODUCT_ID) {
      SerialInterface::printError("[HW][ERROR] Geraet an 0x%02X ist kein ANO-Encoder (Produkt-ID %u).",
                                  ANO_ENCODER_ADDRESSES[i], product_id);
      continue;
    }

    ano_encoders[i].pinModeBulk(ANO_BUTTON_MASK, INPUT_PULLUP);
    ano_encoders[i].setEncoderPosition(0);
    ano_encoders[i].getEncoderDelta();
    cached_ano_buttons[i] = static_cast<uint8_t>(
        ano_encoders[i].digitalReadBulk(ANO_BUTTON_MASK));
    ano_encoder_available[i] = true;
    SerialInterface::printDebug(SerialInterface::Module::Hardware,
                                "Adafruit ANO-Encoder an 0x%02X erfolgreich gestartet.",
                                ANO_ENCODER_ADDRESSES[i]);
  }
  unlock_i2c_bus();

  load_calibration();
}

/**
 * @brief Aktualisiert jeweils eine Achse im Round-Robin-Verfahren.
 */
void update_hardware_cache(void) {
  static unsigned long last_cache_update = 0;
  static unsigned long last_encoder_update = 0;
  static unsigned long last_mcp_update = 0;

  if (millis() - last_cache_update >= CACHE_UPDATE_INTERVAL_MS) {
    last_cache_update = millis();
    
    uint8_t hw_id = get_analog_axis_hardware_id(current_cache_channel);
    const HardwareInputDef* input = find_hardware_input(hw_id);
    if (input != NULL) {
      bool available = input->i2cAddress == 0x48 ? ads1_available : ads2_available;
      if (available && lock_i2c_bus()) {
        Adafruit_ADS1115& ads = input->i2cAddress == 0x48 ? ads1 : ads2;
        cached_raw_axes[current_cache_channel] =
            ads.readADC_SingleEnded(input->channel);
        unlock_i2c_bus();
      }
    }
    
    current_cache_channel = (current_cache_channel + 1) % NUM_ANALOG_AXES;
  }

  if (millis() - last_encoder_update >= ENCODER_POLL_INTERVAL_MS) {
    last_encoder_update = millis();
    for (uint8_t i = 0; i < ANO_ENCODER_COUNT; i++) {
      if (!ano_encoder_available[i] || !lock_i2c_bus()) continue;

      cached_ano_buttons[i] = static_cast<uint8_t>(
          ano_encoders[i].digitalReadBulk(ANO_BUTTON_MASK));
      int64_t accumulated_delta = static_cast<int64_t>(pending_ano_encoder_delta[i]) +
                                  ano_encoders[i].getEncoderDelta();
      if (accumulated_delta > INT32_MAX) accumulated_delta = INT32_MAX;
      if (accumulated_delta < INT32_MIN) accumulated_delta = INT32_MIN;
      pending_ano_encoder_delta[i] = static_cast<int32_t>(accumulated_delta);
      unlock_i2c_bus();
    }
  }

  if (mcp_available &&
      millis() - last_mcp_update >= MCP_CACHE_UPDATE_INTERVAL_MS &&
      lock_i2c_bus()) {
    last_mcp_update = millis();
    cached_mcp_port_a = mcp.readGPIOA();
    unlock_i2c_bus();
  }
}

/**
 * @brief Gibt den gecachten Rohwert der analogen Achse sofort zurueck (ohne I2C-Blockade).
 */
int16_t read_hardware_raw(uint8_t hw_id) {
  if (hw_id == 0 || hw_id >= NUM_HARDWARE_INPUTS) {
    return 0;  
  }

  int8_t axis_index = get_analog_axis_index(hw_id);
  if (axis_index >= 0) {
    return cached_raw_axes[(uint8_t)axis_index];
  }

  const HardwareInputDef* input = find_hardware_input(hw_id);
  if (input == NULL) {
    return 0;
  }

  int8_t encoder_index = get_ano_encoder_index(hw_id);
  if (encoder_index >= 0) {
    return 0;
  }

  if (input->i2cAddress == MCP23017_I2C_ADDRESS &&
      input->channel <= MCP_PIN_A7 && mcp_available) {
    return (cached_mcp_port_a & (1U << input->channel)) == 0 ? 1 : 0;
  }

  for (uint8_t i = 0; i < ANO_ENCODER_COUNT; i++) {
    if (input->i2cAddress == ANO_ENCODER_ADDRESSES[i] &&
        ano_encoder_available[i]) {
      return (cached_ano_buttons[i] & (1U << input->channel)) == 0 ? 1 : 0;
    }
  }

  return 0;
}

int8_t get_rotary_encoder_index(uint8_t hw_id) {
  return get_ano_encoder_index(hw_id);
}

int32_t consume_hardware_encoder_delta(uint8_t hw_id) {
  int8_t encoder_index = get_ano_encoder_index(hw_id);
  if (encoder_index < 0 || !ano_encoder_available[(uint8_t)encoder_index]) {
    return 0;
  }

  int32_t delta = pending_ano_encoder_delta[(uint8_t)encoder_index];
  pending_ano_encoder_delta[(uint8_t)encoder_index] = 0;
  return delta;
}

const char* get_hardware_label(uint8_t hw_id) {
  if (hw_id == 0 || hw_id >= NUM_HARDWARE_INPUTS) {
    return "Kein Geber";
  }
  const HardwareInputDef* input = find_hardware_input(hw_id);
  return input != NULL ? input->label : "Kein Geber";
}

uint8_t get_hardware_input_id_for_option(uint8_t option_index) {
  if (option_index >= NUM_HARDWARE_INPUTS) {
    return 0;
  }
  return AVAILABLE_HARDWARE_INPUTS[option_index].id;
}

uint8_t get_hardware_input_option_for_id(uint8_t hw_id) {
  for (uint8_t i = 0; i < NUM_HARDWARE_INPUTS; i++) {
    if (AVAILABLE_HARDWARE_INPUTS[i].id == hw_id) {
      return i;
    }
  }
  return 0;
}

// --- KALIBRIERUNGS- UND SYSTEM-METHODEN ---

void reset_calibration_to_default(void) {
  sysCalibration.magicMarker = 0xCA11BEF2;
  for (int i = 0; i < NUM_ANALOG_AXES; i++) {
    sysCalibration.axes[i].rawMin = 6560;
    sysCalibration.axes[i].rawCenter = 8759;
    sysCalibration.axes[i].rawMax = 10980;
  }
  sysCalibration.displayBrightness = 80; // Standard Helligkeit: 80%
  sysCalibration.autoDimEnabled = 0;     // Standard Auto-Dimming: Aus (0)
}

bool save_calibration(void) {
  fs::File file = LittleFS.open("/calibration.bin", FILE_WRITE);
  if (!file) {
    SerialInterface::printError("[HW][ERROR] Kalibrierung kann nicht zum Speichern geoeffnet werden.");
    return false;
  }
  size_t written = file.write((const uint8_t*)&sysCalibration,
                              sizeof(SystemCalibrationConfig));
  file.close();
  if (written != sizeof(SystemCalibrationConfig)) {
    SerialInterface::printError("[HW][ERROR] Kalibrierung wurde nicht vollstaendig gespeichert.");
    return false;
  }
  return true;
}

bool load_calibration(void) {
  if (!LittleFS.exists("/calibration.bin")) {
    reset_calibration_to_default();
    save_calibration();
    return false;
  }
  
  fs::File file = LittleFS.open("/calibration.bin", FILE_READ);
  if (!file) {
    reset_calibration_to_default();
    return false;
  }

  if (file.size() == sizeof(LegacySystemCalibrationConfig)) {
    LegacySystemCalibrationConfig legacyCalibration;
    file.read((uint8_t*)&legacyCalibration, sizeof(legacyCalibration));
    file.close();

    if (legacyCalibration.magicMarker != 0xCA11BEF2) {
      reset_calibration_to_default();
      save_calibration();
      return true;
    }

    reset_calibration_to_default();
    for (uint8_t i = 0; i < 4; i++) {
      sysCalibration.axes[i] = legacyCalibration.axes[i];
    }
    sysCalibration.displayBrightness = legacyCalibration.displayBrightness;
    sysCalibration.autoDimEnabled = legacyCalibration.autoDimEnabled;
    memcpy(sysCalibration.senderName, legacyCalibration.senderName,
           sizeof(sysCalibration.senderName));
    save_calibration();
    return true;
  }

  if (file.size() != sizeof(SystemCalibrationConfig)) {
    file.close();
    reset_calibration_to_default();
    save_calibration();
    return true;
  }

  file.read((uint8_t*)&sysCalibration, sizeof(SystemCalibrationConfig));
  file.close();

  if (sysCalibration.magicMarker != 0xCA11BEF2) {
    reset_calibration_to_default();
    save_calibration();
  }
  return true;
}

uint16_t read_hardware_calibrated_pwm(uint8_t hw_id, int16_t raw_val, uint8_t deadband_pct) {
  int8_t axis_index = get_analog_axis_index(hw_id);
  if (axis_index < 0) return 1500;
  
  const AnalogCalibration& cal = sysCalibration.axes[(uint8_t)axis_index];
  int center = cal.rawCenter;
  int min_v = cal.rawMin;
  int max_v = cal.rawMax;

  int max_delta_up = max_v - center;
  int max_delta_down = center - min_v;
  if (max_delta_up < 10) max_delta_up = 10;
  if (max_delta_down < 10) max_delta_down = 10;

  int dynamic_deadband = (int)((float)((max_delta_up > max_delta_down ? max_delta_up : max_delta_down)) * ((float)deadband_pct / 100.0));
  if (dynamic_deadband < 40) dynamic_deadband = 40;

  float pwm_val = 1500.0f;
  if (raw_val > center + dynamic_deadband) {
    float fraction = (float)(raw_val - (center + dynamic_deadband)) / (float)(max_delta_up - dynamic_deadband);
    if (fraction > 1.0f) fraction = 1.0f;
    pwm_val = 1500.0f + (fraction * 500.0f);
  } else if (raw_val < center - dynamic_deadband) {
    float fraction = (float)(center - dynamic_deadband - raw_val) / (float)(max_delta_down - dynamic_deadband);
    if (fraction > 1.0f) fraction = 1.0f;
    pwm_val = 1500.0f - (fraction * 500.0f);
  }

  if (pwm_val < 1000.0f) pwm_val = 1000.0f;
  if (pwm_val > 2000.0f) pwm_val = 2000.0f;
  return (uint16_t)round(pwm_val);
}

int16_t read_hardware_calibrated_percent(uint8_t hw_id, int16_t raw_val, uint8_t deadband_pct) {
  uint16_t pwm = read_hardware_calibrated_pwm(hw_id, raw_val, deadband_pct);
  return (int16_t)((int32_t)(pwm - 1500) / 5);
}

Adafruit_MCP23X17 mcp;
Adafruit_MAX17048 maxlipo;
static unsigned long boot_time_ms = 0;

void init_hardware_extensions(void) {
  boot_time_ms = millis();
  if (!lock_i2c_bus()) {
    SerialInterface::printError("[HW][ERROR] I2C-Bus fuer Erweiterungen nicht verfuegbar.");
    return;
  }

  mcp_available = mcp.begin_I2C(MCP23017_I2C_ADDRESS, &Wire);
  if (mcp_available) {
    for (uint8_t pin = MCP_PIN_A0; pin <= MCP_PIN_A7; pin++) {
      mcp.pinMode(pin, INPUT_PULLUP);
    }
    for (uint8_t pin = MCP_PIN_B0; pin <= MCP_PIN_B3; pin++) {
      mcp.digitalWrite(pin, LOW);
      mcp.pinMode(pin, OUTPUT);
    }
  }
  maxlipo_available = maxlipo.begin(&Wire);
  unlock_i2c_bus();

  if (!mcp_available) {
    SerialInterface::printError("[HW][ERROR] MCP23017 (0x20) nicht gefunden!");
  } else {
    SerialInterface::printDebug(SerialInterface::Module::Hardware,
                                "MCP23017 (0x20) gestartet: Port A0-A7 Eingaben, B0-B3 Ausgaenge.");
  }
  if (!maxlipo_available) {
    SerialInterface::printError("[HW][ERROR] MAX17048 nicht gefunden!");
  }
}

static const uint8_t BACKLIGHT_LEDC_CHANNEL = 4;

void init_backlight(void) {
  pinMode(BACKLIGHT_PIN, OUTPUT);
  ledcSetup(BACKLIGHT_LEDC_CHANNEL, BACKLIGHT_FREQ, BACKLIGHT_RES_BITS);
  ledcAttachPin(BACKLIGHT_PIN, BACKLIGHT_LEDC_CHANNEL);
  set_display_brightness(sysCalibration.displayBrightness);
}

void set_display_brightness(uint8_t percent) {
  if (percent < 10) percent = 10;
  if (percent > 100) percent = 100;
  ledcWrite(BACKLIGHT_LEDC_CHANNEL, (255 * percent) / 100);
}

void mcp_pin_mode(uint8_t pin, uint8_t mode) {
  if (mcp_available && pin < 16 && lock_i2c_bus()) {
    mcp.pinMode(pin, mode);
    unlock_i2c_bus();
  }
}
void mcp_digital_write(uint8_t pin, uint8_t val) {
  if (mcp_available && pin < 16 && lock_i2c_bus()) {
    mcp.digitalWrite(pin, val);
    unlock_i2c_bus();
  }
}
bool mcp_digital_read(uint8_t pin) {
  if (!mcp_available || pin >= 16 || !lock_i2c_bus()) return false;
  bool value = mcp.digitalRead(pin) == HIGH;
  unlock_i2c_bus();
  return value;
}

float get_battery_voltage(void) {
  if (!maxlipo_available || !lock_i2c_bus()) return 0.0f;
  float voltage = maxlipo.cellVoltage();
  unlock_i2c_bus();
  return isnan(voltage) ? 0.0f : voltage;
}

float get_battery_percentage(void) {
  if (!maxlipo_available || !lock_i2c_bus()) return 0.0f;
  float percentage = maxlipo.cellPercent();
  unlock_i2c_bus();
  return isnan(percentage) ? 0.0f : percentage;
}

uint32_t get_uptime_seconds(void) { return (millis() - boot_time_ms) / 1000; }

float get_battery_charge_rate(void) {
  if (!maxlipo_available || !lock_i2c_bus()) return 0.0f;
  float rate = maxlipo.chargeRate();
  unlock_i2c_bus();
  return isnan(rate) ? 0.0f : rate;
}

bool is_battery_charging(void) { return get_battery_charge_rate() > 0.0f; }
uint32_t get_estimated_charging_seconds(void) { return 3600; }
uint32_t get_estimated_remaining_seconds(void) { return 7200; }
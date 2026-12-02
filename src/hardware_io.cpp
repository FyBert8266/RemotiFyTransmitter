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
  { 1, "Joystick L X", 0x48, 0 },  
  { 2, "Joystick L Y", 0x48, 1 },  
  { 3, "Joystick R X", 0x49, 0 },
  { 4, "Joystick R Y", 0x49, 1 },
  { 5, "ANO 1 Auf", 0x4A, 2 },
  { 6, "ANO 1 Links", 0x4A, 3 },
  { 7, "ANO 1 Ab", 0x4A, 4 },
  { 8, "ANO 1 Rechts", 0x4A, 5 },
  { 9, "Joystick 3 X", 0x48, 2 },
  { 10, "Joystick 3 Y", 0x48, 3 },
  { 11, "Joystick 4 X", 0x49, 2 },
  { 12, "Joystick 4 Y", 0x49, 3 },
  { 13, "ANO 1 Mitte", 0x4A, 1 },
  { 14, "ANO 1 Encoder", 0x4A, 0 },
  { 15, "ANO 2 Auf", 0x4B, 2 },
  { 16, "ANO 2 Links", 0x4B, 3 },
  { 17, "ANO 2 Ab", 0x4B, 4 },
  { 18, "ANO 2 Rechts", 0x4B, 5 },
  { 19, "ANO 2 Mitte", 0x4B, 1 },
  { 20, "ANO 2 Encoder", 0x4B, 0 }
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
static const uint8_t CACHE_UPDATE_INTERVAL_MS = 2;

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
  pinMode(I2C_SDA_PIN, INPUT_PULLUP);
  pinMode(I2C_SCL_PIN, INPUT_PULLUP);
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, 400000);  // 400 kHz I2C-Takt (Fast Mode)
  Wire.setTimeOut(2);                           // 2 ms Timeout
  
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
  
  load_calibration();
}

/**
 * @brief Aktualisiert jeweils eine Achse im Round-Robin-Verfahren.
 */
void update_hardware_cache(void) {
  static unsigned long last_cache_update = 0;
  static unsigned long last_encoder_update = 0;

  if (millis() - last_cache_update >= CACHE_UPDATE_INTERVAL_MS) {
    last_cache_update = millis();
    
    uint8_t hw_id = get_analog_axis_hardware_id(current_cache_channel);
    const HardwareInputDef& input = AVAILABLE_HARDWARE_INPUTS[hw_id];
    bool available = input.i2cAddress == 0x48 ? ads1_available : ads2_available;
    if (available) {
      Adafruit_ADS1115& ads = input.i2cAddress == 0x48 ? ads1 : ads2;
      cached_raw_axes[current_cache_channel] =
          ads.readADC_SingleEnded(input.channel);
    }
    
    current_cache_channel = (current_cache_channel + 1) % NUM_ANALOG_AXES;
  }

  if (millis() - last_encoder_update >= ENCODER_POLL_INTERVAL_MS) {
    last_encoder_update = millis();
    for (uint8_t i = 0; i < ANO_ENCODER_COUNT; i++) {
      if (!ano_encoder_available[i]) continue;

      cached_ano_buttons[i] = static_cast<uint8_t>(
          ano_encoders[i].digitalReadBulk(ANO_BUTTON_MASK));
      int64_t accumulated_delta = static_cast<int64_t>(pending_ano_encoder_delta[i]) +
                                  ano_encoders[i].getEncoderDelta();
      if (accumulated_delta > INT32_MAX) accumulated_delta = INT32_MAX;
      if (accumulated_delta < INT32_MIN) accumulated_delta = INT32_MIN;
      pending_ano_encoder_delta[i] = static_cast<int32_t>(accumulated_delta);
    }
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

  const HardwareInputDef& input = AVAILABLE_HARDWARE_INPUTS[hw_id];
  int8_t encoder_index = get_ano_encoder_index(hw_id);
  if (encoder_index >= 0 || input.channel == 0) {
    return 0;
  }

  for (uint8_t i = 0; i < ANO_ENCODER_COUNT; i++) {
    if (input.i2cAddress == ANO_ENCODER_ADDRESSES[i] &&
        ano_encoder_available[i]) {
      return (cached_ano_buttons[i] & (1U << input.channel)) == 0 ? 1 : 0;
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
  return AVAILABLE_HARDWARE_INPUTS[hw_id].label;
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

void save_calibration(void) {
  fs::File file = LittleFS.open("/calibration.bin", FILE_WRITE);
  if (!file) return;
  file.write((const uint8_t*)&sysCalibration, sizeof(SystemCalibrationConfig));
  file.close();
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
  mcp.begin_I2C(0x20, &Wire);
  maxlipo.begin(&Wire);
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

void mcp_pin_mode(uint8_t pin, uint8_t mode) { mcp.pinMode(pin, mode); }
void mcp_digital_write(uint8_t pin, uint8_t val) { mcp.digitalWrite(pin, val); }
bool mcp_digital_read(uint8_t pin) { return mcp.digitalRead(pin); }

float get_battery_voltage(void) { float v = maxlipo.cellVoltage(); return isnan(v) ? 0.0f : v; }
float get_battery_percentage(void) { float p = maxlipo.cellPercent(); return isnan(p) ? 0.0f : p; }
uint32_t get_uptime_seconds(void) { return (millis() - boot_time_ms) / 1000; }
bool is_battery_charging(void) { float rate = maxlipo.chargeRate(); return isnan(rate) ? false : (rate > 0.0f); }
uint32_t get_estimated_charging_seconds(void) { return 3600; }
uint32_t get_estimated_remaining_seconds(void) { return 7200; }
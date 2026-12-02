/**
 * @file channel_processor.cpp
 * @version 1.0.4
 * @brief Implementierung der Signalverarbeitung im PWM-Standard (1000 bis 2000 us) (v1.0.4).
 * @Version_info v1.0.4: Sicherheits-Fixierung des WINCH-Kanals auf 1500 us bei aktivem Winden-Sperrschalter sowie einheitliche Debug-/VRAM-Struktur.
 */


#include <Arduino.h>
#include <string.h>
#include <lvgl.h>
#include "SerialInterface.h"
#include "config_types.h"
#include "channel_processor.h"
#include "hardware_io.h"
#include "dashboard_page.h"

// Interner Puffer fuer die Daempfung (gleitender Mittelwert pro Kanal in PWM-Einheiten)
static float lastProcessedValues[MAX_CHANNELS] = {1500.0f};
static uint16_t latestProcessedValues[MAX_CHANNELS] = {1500};
static uint16_t latestRawInputValues[MAX_CHANNELS] = {1500};
static portMUX_TYPE latestProcessedValuesMux = portMUX_INITIALIZER_UNLOCKED;

static void store_latest_processed_value(int channel_idx, uint16_t value) {
  portENTER_CRITICAL(&latestProcessedValuesMux);
  latestProcessedValues[channel_idx] = value;
  portEXIT_CRITICAL(&latestProcessedValuesMux);
}

static void store_latest_raw_input_value(int channel_idx, uint16_t value) {
  portENTER_CRITICAL(&latestProcessedValuesMux);
  latestRawInputValues[channel_idx] = value;
  portEXIT_CRITICAL(&latestProcessedValuesMux);
}

uint16_t getLatestProcessedChannelValue(int channel_idx) {
  if (channel_idx < 0 || channel_idx >= MAX_CHANNELS) return 1500;

  portENTER_CRITICAL(&latestProcessedValuesMux);
  uint16_t value = latestProcessedValues[channel_idx];
  portEXIT_CRITICAL(&latestProcessedValuesMux);
  return value;
}

uint16_t getLatestRawChannelInputValue(int channel_idx) {
  if (channel_idx < 0 || channel_idx >= MAX_CHANNELS) return 1500;

  portENTER_CRITICAL(&latestProcessedValuesMux);
  uint16_t value = latestRawInputValues[channel_idx];
  portEXIT_CRITICAL(&latestProcessedValuesMux);
  return value;
}

/**
 * @brief Gibt den aktuellen LVGL-Speicherstatus aus (einheitliche VRAM-Diagnose).
 * @param tag Bezeichner fuer die Ausgabe.
 */
static void print_vram_status(const char *tag) {
  if (SerialInterface::isModuleEnabled(SerialInterface::Module::Memory)) {
  lv_mem_monitor_t mon;
  lv_mem_monitor(&mon);
  SerialInterface::printDebug(SerialInterface::Module::Memory, "[VRAM DIAGNOSE] [%s] Auslastung: %d%% | Groesster freier Block: %u Bytes\n",
                tag,
                (int)mon.used_pct,
                (unsigned int)mon.free_biggest_size);
  }
}

#pragma region CHANNEL_PIPELINE
static uint16_t process_channel_value(const ChannelConfig &chan,
                                      uint16_t raw_pwm,
                                      float previous_processed,
                                      float *next_processed) {
  if (strcmp(chan.name, "WINCH") == 0 && is_winch_locked()) {
    if (next_processed) *next_processed = 1500.0f;
    return 1500;
  }

  bool analog_stick_input =
      chan.behaviour == BEHAVIOUR_STICK &&
      get_analog_axis_index(chan.hardwareInputChannel) >= 0;
  if (chan.type == TYPE_DIGITAL && !analog_stick_input) {
    bool state = (raw_pwm > 1500);
    int min_pct = (chan.constrainMin != 0 || chan.constrainMax != 0)
        ? chan.constrainMin : -100;
    int max_pct = (chan.constrainMin != 0 || chan.constrainMax != 0)
        ? chan.constrainMax : 100;
    uint16_t pwm_min = 1500 + (min_pct * 5);
    uint16_t pwm_max = 1500 + (max_pct * 5);
    uint16_t digital_pwm = state ? pwm_max : pwm_min;
    if (chan.invert) digital_pwm = state ? pwm_min : pwm_max;
    return digital_pwm;
  }

  float val = (float)raw_pwm - 1500.0f;
  if (chan.deadband > 0) {
    float db = (float)chan.deadband * 5.0f;
    if (abs(val) <= db) {
      val = 0.0f;
    } else if (val > 0) {
      val = (val - db) * (500.0f / (500.0f - db));
    } else {
      val = (val + db) * (500.0f / (500.0f - db));
    }
  }

  if (chan.invert) val = -val;
  val += (float)chan.trim * 5.0f;

  if (chan.curveType == CURVE_PROGRESSIVE) {
    float normalized = val / 500.0f;
    float gain = (float)chan.curveGain / 100.0f;
    val = 500.0f * (normalized * normalized * normalized * gain +
                    normalized * (1.0f - gain));
  } else if (chan.curveType == CURVE_DEGRESSIVE) {
    float normalized = val / 500.0f;
    float gain = (float)chan.curveGain / 100.0f;
    val = 500.0f * (copysign(sqrt(abs(normalized)), normalized) * gain +
                    normalized * (1.0f - gain));
  }

  float min_limit = -500.0f * (float)abs(chan.constrainMin) / 100.0f;
  float max_limit = 500.0f * (float)abs(chan.constrainMax) / 100.0f;
  if (chan.constrainMin == 0 && chan.constrainMax == 0) {
    min_limit = -500.0f;
    max_limit = 500.0f;
  }
  if (val < min_limit) val = min_limit;
  if (val > max_limit) val = max_limit;

  float current_abs_dev = abs(val);
  float last_abs_dev = abs(previous_processed - 1500.0f);
  // UI-Werte 0..100 werden fuer die interne Daempfung mit Faktor 5 skaliert.
  float damping = current_abs_dev > last_abs_dev
      ? (float)chan.dampingForward * 5.0f
      : (float)chan.dampingReturn * 5.0f;
  float target_pwm = 1500.0f + val;
  if (damping > 0) {
    float alpha = 1.0f / (1.0f + (damping * 0.1f));
    target_pwm = previous_processed +
                 alpha * (target_pwm - previous_processed);
  }
  if (next_processed) *next_processed = target_pwm;

  uint16_t final_pwm = (uint16_t)round(target_pwm);
  if (final_pwm < 1000) final_pwm = 1000;
  if (final_pwm > 2000) final_pwm = 2000;

  if (strcmp(chan.name, "WINCH") == 0 && is_winch_locked()) {
    if (next_processed) *next_processed = 1500.0f;
    final_pwm = 1500;
  }
  return final_pwm;
}

uint16_t previewProcessedChannelValue(const ChannelConfig &channel,
                                      uint16_t raw_pwm,
                                      uint16_t previous_output) {
  float next_processed = (float)previous_output;
  return process_channel_value(channel, raw_pwm,
                               (float)previous_output, &next_processed);
}

/**
 * @brief Berechnet den verarbeiteten PWM-Kanalwert (1000 bis 2000 us) gemaess ChannelConfig.
 */
uint16_t calculateProcessedChannelValue(const ModelConfig &config, int channel_idx, uint16_t raw_pwm) {
  if (channel_idx < 0 || channel_idx >= config.channelCount || channel_idx >= MAX_CHANNELS) {
    return 1500;
  }

  const ChannelConfig &chan = config.channels[channel_idx];
  store_latest_raw_input_value(channel_idx, raw_pwm);

  float next_processed = lastProcessedValues[channel_idx];
  uint16_t final_pwm = process_channel_value(
      chan, raw_pwm, lastProcessedValues[channel_idx], &next_processed);
  lastProcessedValues[channel_idx] = next_processed;
  store_latest_processed_value(channel_idx, final_pwm);

  if (SerialInterface::isModuleEnabled(SerialInterface::Module::Channels)) {
    static unsigned long lastDebugLog = 0;
    if (millis() - lastDebugLog > 500 &&
        SerialInterface::isChannelEnabled(channel_idx)) {
      lastDebugLog = millis();
      SerialInterface::printDebug(
          SerialInterface::Module::Channels,
          "[DEBUG] Kanal %d [%s] -> Roh-PWM: %u us | Verarbeitet-PWM: %u us\n",
          channel_idx + 1, chan.name, raw_pwm, final_pwm);
    }
  }

  return final_pwm;
}
#pragma endregion
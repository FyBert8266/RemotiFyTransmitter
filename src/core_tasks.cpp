/**
 * @file core_tasks.cpp
 * @version 1.0.1
 * @brief Implementierung des Echtzeit-Tasks auf Core 0 (I2C-Polling, Channel-Processor, ESP-NOW) (v1.0.1).
 * @Version_info v1.0.1: Kopplung des WINCH-Kanals an Sperrzustand (1500 us Fixierung), 50%-Button-Auslenkung und groessere Auslenkung zwischen Button und Hardware-IO.
 */


#include "core_tasks.h"
#include "hardware_io.h"
#include "channel_processor.h"
#include "espnow_comm.h"
#include "dashboard_page.h"
#include "audio_module.h"
#include "SerialInterface.h"
#include "RemotiFyProtocol.h"
#include <esp_now.h>
#include <stdlib.h>
#include <string.h>

#pragma region GLOBALS_AND_STATICS
portMUX_TYPE configMux = portMUX_INITIALIZER_UNLOCKED;

static TaskHandle_t core0TaskHandle = NULL;
static volatile float core0_hz = 0.0f;
static ModelConfig localConfigCopy;
static ModelConfig fingerprintConfig;
static int64_t rotary_encoder_steps[2] = { 0, 0 };
static int64_t rotary_channel_steps[MAX_CHANNELS] = { 0 };
static float stick_target_pwm[MAX_CHANNELS];
static unsigned long stick_last_update_ms[MAX_CHANNELS] = { 0 };
static uint8_t tracked_hardware_input[MAX_CHANNELS] = { 0 };
static uint8_t tracked_channel_type[MAX_CHANNELS] = { 0 };
static uint8_t tracked_behaviour[MAX_CHANNELS] = { 0 };
static bool digital_button_down[MAX_CHANNELS] = { false };
static bool digital_button_candidate[MAX_CHANNELS] = { false };
static unsigned long digital_button_candidate_since_ms[MAX_CHANNELS] = { 0 };
static unsigned long digital_button_pressed_since_ms[MAX_CHANNELS] = { 0 };
static bool digital_button_latched_on_press[MAX_CHANNELS] = { false };
static bool digital_long_press_handled[MAX_CHANNELS] = { false };
static bool digital_toggle_state[MAX_CHANNELS] = { false };
static bool digital_channel_output_state[MAX_CHANNELS] = { false };
static bool channel_control_state_initialized[MAX_CHANNELS] = { false };
static portMUX_TYPE digitalToggleMux = portMUX_INITIALIZER_UNLOCKED;
static const unsigned long DIGITAL_TOGGLE_DEBOUNCE_MS = 30;
static const unsigned long LONG_PRESS_TOGGLE_THRESHOLD_MS = 2000;

// Externer Bezug auf den virtuellen Rohwert-Puffer aus dem Dashboard
extern uint16_t virtual_channel_raw[MAX_CHANNELS];

// Externe Referenzen aus dem Haupt-Sketch und espnow_comm
extern ModelConfig currentConfig;
extern uint8_t receiverMAC[];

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

static uint8_t count_configured_states(const char *states, size_t capacity) {
  uint8_t count = 0;
  bool token_has_text = false;

  for (size_t i = 0; i <= capacity; i++) {
    char ch = i < capacity ? states[i] : '\0';
    if (ch == '\0' || ch == ',') {
      if (token_has_text) {
        count++;
        token_has_text = false;
      }
      if (ch == '\0') break;
    } else if (ch != ' ' && ch != '\t') {
      token_has_text = true;
    }
  }

  return count;
}

bool get_digital_toggle_state(int channel_idx) {
  if (channel_idx < 0 || channel_idx >= MAX_CHANNELS) return false;

  bool state;
  portENTER_CRITICAL(&digitalToggleMux);
  state = digital_toggle_state[channel_idx];
  portEXIT_CRITICAL(&digitalToggleMux);
  return state;
}

bool get_digital_channel_output_state(int channel_idx) {
  if (channel_idx < 0 || channel_idx >= MAX_CHANNELS) return false;

  bool state;
  portENTER_CRITICAL(&digitalToggleMux);
  state = digital_channel_output_state[channel_idx];
  portEXIT_CRITICAL(&digitalToggleMux);
  return state;
}

static uint16_t get_rotary_channel_pwm(const ChannelConfig &channel,
                                      int64_t encoder_steps) {
  if (channel.type == TYPE_MULTI_STATE) {
    uint8_t state_count = count_configured_states(
        channel.states, sizeof(channel.states));
    if (state_count == 0) return 1500;
    if (state_count == 1) return 1500;

    int64_t state_index = encoder_steps % state_count;
    if (state_index < 0) state_index += state_count;
    return static_cast<uint16_t>(
        1000 + (state_index * 1000) / (state_count - 1));
  }

  uint8_t increment = channel.increment > 0 ? channel.increment : 20;
  int64_t pwm = 1500 + (encoder_steps * increment);
  if (pwm < 1000) pwm = 1000;
  if (pwm > 2000) pwm = 2000;
  return static_cast<uint16_t>(pwm);
}

static bool apply_rotary_channel_delta(int64_t &encoder_steps,
                                       const ChannelConfig &channel,
                                       int32_t delta) {
  if (delta == 0) return false;

  uint8_t increment = channel.increment > 0 ? channel.increment : 20;
  int32_t min_percent = channel.constrainMin;
  int32_t max_percent = channel.constrainMax;
  if (min_percent < 0) min_percent = -min_percent;
  if (max_percent < 0) max_percent = -max_percent;

  int64_t min_pwm = 1500 - (static_cast<int64_t>(min_percent) * 5);
  int64_t max_pwm = 1500 + (static_cast<int64_t>(max_percent) * 5);
  if (channel.constrainMin == 0 && channel.constrainMax == 0) {
    min_pwm = 1000;
    max_pwm = 2000;
  }

  int64_t current_pwm = 1500 + (encoder_steps * increment);
  if (delta > 0) {
    if (current_pwm >= max_pwm) return true;

    int64_t steps_to_limit = ((max_pwm - current_pwm) / increment) + 1;
    int64_t accepted_steps = delta < steps_to_limit ? delta : steps_to_limit;
    encoder_steps += accepted_steps;
    return accepted_steps < delta;
  } else {
    if (current_pwm <= min_pwm) return true;

    int64_t requested_steps = -static_cast<int64_t>(delta);
    int64_t steps_to_limit = ((current_pwm - min_pwm) / increment) + 1;
    int64_t accepted_steps =
        requested_steps < steps_to_limit ? requested_steps : steps_to_limit;
    encoder_steps -= accepted_steps;
    return accepted_steps < requested_steps;
  }
}
#pragma endregion

#pragma region CORE0_REALTIME_TASK
/**
 * @brief FreeRTOS Task auf Core 0 fuer deterministische Hardware-Abfrage und Funkuebertragung.
 * @param pvParameters Optionaler Task-Parameter (ungenutzt).
 */
static void core0_realtime_task(void *pvParameters) {
  if (SerialInterface::isModuleEnabled(SerialInterface::Module::Core)) {
  SerialInterface::printDebug(SerialInterface::Module::Core, "[CORE 0] Echtzeit-Task gestartet auf Core %d.", xPortGetCoreID());
  }
  print_vram_status("Core0 RT Task Start");

  unsigned long lastSend = 0;
  uint32_t cycle_counter = 0;
  unsigned long last_hz_check = millis();
  uint32_t liveSequence = 0;
  uint32_t cachedConfigFingerprint = 0;
  bool configFingerprintInitialized = false;

  for (;;) {
    // 1. Nicht-blockierendes I2C-Caching der analogen Achsen (Round-Robin)
    update_hardware_cache();

    // 2. Zyklisches Berechnen und Senden der Live-Steuerdaten alle 15ms (~66 Hz)
    unsigned long now = millis();
    if (now - lastSend >= 15) {
      lastSend = now;

      // Thread-sicheres Kopieren der aktuellen Konfiguration von Core 1
      portENTER_CRITICAL(&configMux);
      memcpy(&localConfigCopy, &currentConfig, sizeof(ModelConfig));
      portEXIT_CRITICAL(&configMux);

      remotify::LiveControl liveData = {};
      liveData.sequence = ++liveSequence;
      memcpy(liveData.modelMac, receiverMAC, 6);
      liveData.modelRevision = getRemotifyModelRevision();
      liveData.gearboxMode = static_cast<uint8_t>(
          is_automatic_gear_mode_enabled()
              ? remotify::GearboxMode::Auto
              : remotify::GearboxMode::Manual);
      liveData.forwardGearLimit = get_remotify_forward_gear_limit();
      liveData.activeMask = getRemotifyActiveMask();
      for (uint8_t channel = 0; channel < remotify::kChannelCount; ++channel) {
        liveData.channelPwm[channel] = 1500;
      }
      const uint8_t rotary_hardware_ids[2] = {
        HARDWARE_INPUT_ANO1_ENCODER,
        HARDWARE_INPUT_ANO2_ENCODER
      };
      int32_t rotary_encoder_deltas[2] = { 0, 0 };
      bool rotary_limit_reached[2] = { false, false };
      for (uint8_t encoder_index = 0; encoder_index < 2; encoder_index++) {
        int32_t delta = consume_hardware_encoder_delta(
            rotary_hardware_ids[encoder_index]);
        rotary_encoder_deltas[encoder_index] = delta;
        rotary_encoder_steps[encoder_index] += delta;
        if (rotary_encoder_steps[encoder_index] > 1000000000LL) {
          rotary_encoder_steps[encoder_index] = 1000000000LL;
        } else if (rotary_encoder_steps[encoder_index] < -1000000000LL) {
          rotary_encoder_steps[encoder_index] = -1000000000LL;
        }
      }

      if (!configFingerprintInitialized ||
          memcmp(&fingerprintConfig, &localConfigCopy, sizeof(ModelConfig)) != 0) {
        fingerprintConfig = localConfigCopy;
        cachedConfigFingerprint = model_config_fingerprint(localConfigCopy);
        configFingerprintInitialized = true;
      }
      for (int i = 0; i < localConfigCopy.channelCount && i < MAX_CHANNELS; i++) {
        if (i >= 16 || !(liveData.activeMask & (1UL << i))) continue;
        const ChannelConfig &channel = localConfigCopy.channels[i];
        uint8_t hw_id = channel.hardwareInputChannel;
        uint16_t raw_pwm = 1500;
        int8_t rotary_index = get_rotary_encoder_index(hw_id);
        bool control_state_changed =
            !channel_control_state_initialized[i] ||
            tracked_hardware_input[i] != hw_id ||
            tracked_channel_type[i] != channel.type ||
            tracked_behaviour[i] != channel.behaviour;

        if (control_state_changed) {
          tracked_hardware_input[i] = hw_id;
          tracked_channel_type[i] = channel.type;
          tracked_behaviour[i] = channel.behaviour;
          channel_control_state_initialized[i] = true;
          portENTER_CRITICAL(&digitalToggleMux);
          digital_toggle_state[i] = false;
          digital_channel_output_state[i] = false;
          portEXIT_CRITICAL(&digitalToggleMux);
          digital_button_down[i] = read_hardware_raw(hw_id) != 0;
          digital_button_candidate[i] = digital_button_down[i];
          digital_button_candidate_since_ms[i] = now;
          digital_button_pressed_since_ms[i] = now;
          digital_button_latched_on_press[i] = false;
          digital_long_press_handled[i] = false;
          stick_target_pwm[i] = 1500.0f;
          stick_last_update_ms[i] = now;
          if (rotary_index >= 0) {
            rotary_channel_steps[i] =
                rotary_encoder_steps[static_cast<uint8_t>(rotary_index)];
          }
        }

        if (get_analog_axis_index(hw_id) >= 0) {
          int16_t raw_val = read_hardware_raw(hw_id);
          if (channel.behaviour == BEHAVIOUR_STICK) {
            int16_t input_percent = read_hardware_calibrated_percent(
                hw_id, raw_val, channel.deadband);
            unsigned long elapsed_ms = now - stick_last_update_ms[i];
            if (elapsed_ms > 60) elapsed_ms = 60;
            stick_last_update_ms[i] = now;

            uint8_t increment = channel.increment > 0 ? channel.increment : 20;
            float delta = ((float)input_percent * (float)increment *
                           (float)elapsed_ms) / 1500.0f;
            float next_target = stick_target_pwm[i] + delta;
            if (next_target < 1000.0f) next_target = 1000.0f;
            if (next_target > 2000.0f) next_target = 2000.0f;
            stick_target_pwm[i] = next_target;
            raw_pwm = (uint16_t)roundf(next_target);
          } else {
            raw_pwm = read_hardware_calibrated_pwm(
                hw_id, raw_val, channel.deadband);
          }
        } else if (rotary_index >= 0) {
          int64_t encoder_steps =
              rotary_encoder_steps[static_cast<uint8_t>(rotary_index)];
          if (channel.type == TYPE_ANALOG) {
            uint8_t encoder_index = static_cast<uint8_t>(rotary_index);
            if (!control_state_changed) {
              rotary_limit_reached[encoder_index] =
                  apply_rotary_channel_delta(
                      rotary_channel_steps[i], channel,
                      rotary_encoder_deltas[encoder_index]) ||
                  rotary_limit_reached[encoder_index];
            }
            encoder_steps = rotary_channel_steps[i];
          }
          raw_pwm = get_rotary_channel_pwm(channel, encoder_steps);
        } else if (hw_id > 0 && hw_id < NUM_HARDWARE_INPUTS) {
          bool button_edge_processed = false;
          bool button_edge_rising = false;
          bool toggle_output_changed = false;
          bool toggle_output_active = false;
          bool long_press_toggle_changed = false;
          bool long_press_toggle_active = false;
          bool button_down = read_hardware_raw(hw_id) != 0;
          if (button_down != digital_button_candidate[i]) {
            digital_button_candidate[i] = button_down;
            digital_button_candidate_since_ms[i] = now;
          }

          if (digital_button_candidate[i] != digital_button_down[i] &&
              now - digital_button_candidate_since_ms[i] >=
                  DIGITAL_TOGGLE_DEBOUNCE_MS) {
            digital_button_down[i] = digital_button_candidate[i];
            button_edge_processed = true;
            button_edge_rising = digital_button_down[i];
            if (digital_button_down[i]) {
              digital_button_pressed_since_ms[i] =
                  digital_button_candidate_since_ms[i];
              digital_long_press_handled[i] = false;
              portENTER_CRITICAL(&digitalToggleMux);
              digital_button_latched_on_press[i] = digital_toggle_state[i];
              if (channel.behaviour == BEHAVIOUR_TOGGLE) {
                digital_toggle_state[i] = !digital_toggle_state[i];
                toggle_output_active = digital_toggle_state[i];
                toggle_output_changed = true;
              }
              portEXIT_CRITICAL(&digitalToggleMux);
            } else if (channel.behaviour == BEHAVIOUR_LONG_PRESS_TOGGLE) {
              unsigned long press_duration =
                  digital_button_candidate_since_ms[i] -
                  digital_button_pressed_since_ms[i];
              if (press_duration > LONG_PRESS_TOGGLE_THRESHOLD_MS) {
                if (!digital_long_press_handled[i]) {
                  bool new_toggle_state =
                      !digital_button_latched_on_press[i];
                  portENTER_CRITICAL(&digitalToggleMux);
                  digital_toggle_state[i] = new_toggle_state;
                  portEXIT_CRITICAL(&digitalToggleMux);
                  digital_long_press_handled[i] = true;
                  long_press_toggle_changed = true;
                  long_press_toggle_active = new_toggle_state;
                }
              } else if (digital_button_latched_on_press[i]) {
                portENTER_CRITICAL(&digitalToggleMux);
                long_press_toggle_changed = digital_toggle_state[i];
                digital_toggle_state[i] = false;
                portEXIT_CRITICAL(&digitalToggleMux);
                long_press_toggle_active = false;
              }
            }
          }

          if (channel.behaviour == BEHAVIOUR_TOGGLE) {
            bool toggle_state;
            portENTER_CRITICAL(&digitalToggleMux);
            toggle_state = digital_toggle_state[i];
            portEXIT_CRITICAL(&digitalToggleMux);
            raw_pwm = toggle_state ? 2000 : 1000;
          } else if (channel.behaviour == BEHAVIOUR_LONG_PRESS_TOGGLE) {
            if (button_down && digital_button_down[i] &&
                !digital_long_press_handled[i] &&
                now - digital_button_pressed_since_ms[i] >
                    LONG_PRESS_TOGGLE_THRESHOLD_MS) {
              bool new_toggle_state = !digital_button_latched_on_press[i];
              portENTER_CRITICAL(&digitalToggleMux);
              digital_toggle_state[i] = new_toggle_state;
              portEXIT_CRITICAL(&digitalToggleMux);
              digital_long_press_handled[i] = true;
              long_press_toggle_changed = true;
              long_press_toggle_active = new_toggle_state;
            }

            bool toggle_state;
            portENTER_CRITICAL(&digitalToggleMux);
            toggle_state = digital_toggle_state[i];
            digital_channel_output_state[i] =
                (digital_button_down[i] &&
                 !digital_long_press_handled[i] &&
                 !digital_button_latched_on_press[i]) || toggle_state;
            portEXIT_CRITICAL(&digitalToggleMux);
            raw_pwm = digital_channel_output_state[i] ? 2000 : 1000;
          } else {
            raw_pwm = button_down ? 2000 : 1000;
          }
          if (channel.behaviour != BEHAVIOUR_LONG_PRESS_TOGGLE) {
            portENTER_CRITICAL(&digitalToggleMux);
            digital_channel_output_state[i] = raw_pwm > 1500;
            portEXIT_CRITICAL(&digitalToggleMux);
          }
          if (!control_state_changed && button_edge_processed &&
              button_edge_rising) {
            switch (channel.behaviour) {
              case BEHAVIOUR_MOMENTARY:
              case BEHAVIOUR_LONG_PRESS_TOGGLE:
                trigger_audio_feedback(AUDIO_EVENT_HARDWARE_BUTTON);
                break;
              case BEHAVIOUR_TOGGLE:
              default:
                break;
            }
          }
          if (!control_state_changed && toggle_output_changed) {
            if (channel.behaviour == BEHAVIOUR_TOGGLE) {
              trigger_audio_feedback(AUDIO_EVENT_HARDWARE_BUTTON_TOGGLE,
                                     toggle_output_active);
            }
          }
          if (!control_state_changed && long_press_toggle_changed) {
            trigger_audio_feedback(AUDIO_EVENT_HARDWARE_BUTTON_LATCHED,
                                   long_press_toggle_active);
          }
        } else {
          // hw_id == 0: Virtueller Geber (UI-Schalter / Dashboard Lichter)
          raw_pwm = virtual_channel_raw[i];
        }

        // Sonderlogik fuer den WINCH-Kanal: Sperre (1500 us) oder groessere Auslenkung (50%-Buttons vs. HW-IO)
        if (strcmp(localConfigCopy.channels[i].name, "WINCH") == 0) {
          if (is_winch_locked()) {
            raw_pwm = 1500;
          } else {
            uint16_t btn_pwm = get_winch_button_target_pwm(i);
            uint16_t hw_winch_pwm = get_winch_hardware_pwm(i);
            int btn_dev = abs((int)btn_pwm - 1500);
            int hw_dev = abs((int)hw_winch_pwm - 1500);
            raw_pwm = (btn_dev >= hw_dev) ? btn_pwm : hw_winch_pwm;
          }
        }

        uint16_t pwm = calculateProcessedChannelValue(localConfigCopy, i, raw_pwm);
        int16_t modelMin = 0;
        int16_t modelMax = 0;
        int16_t centerOffset = 0;
        if (getRemotifyChannelOutputConfig(
                static_cast<uint8_t>(i), &modelMin, &modelMax,
                &centerOffset)) {
          int32_t constrainedPwm = static_cast<int32_t>(pwm) + centerOffset;
          const int32_t minimumPwm = 1500 + modelMin;
          const int32_t maximumPwm = 1500 + modelMax;
          if (constrainedPwm < minimumPwm) constrainedPwm = minimumPwm;
          if (constrainedPwm > maximumPwm) constrainedPwm = maximumPwm;
          pwm = static_cast<uint16_t>(constrainedPwm);
        }
        if (pwm < 1000) pwm = 1000;
        if (pwm > 2000) pwm = 2000;
        liveData.channelPwm[i] = pwm;

        if (strcmp(localConfigCopy.channels[i].name, "WINCH") == 0 && is_winch_locked()) {
          liveData.channelPwm[i] = 1500;
        }
      }

      for (uint8_t encoder_index = 0; encoder_index < 2; encoder_index++) {
        int32_t delta = rotary_encoder_deltas[encoder_index];
        if (delta != 0) {
          trigger_audio_feedback(
              rotary_limit_reached[encoder_index]
                  ? AUDIO_EVENT_ENCODER_LIMIT : AUDIO_EVENT_ENCODER,
              delta > 0);
        }
      }

      if (!remotifyControlReady) {
        for (uint8_t channel = 0;
             channel < remotify::kChannelCount; ++channel) {
          liveData.channelPwm[channel] = 1500;
        }
      }

      // Ziel-MAC aus aktiver Modellauswahl oder Fallback receiverMAC verwenden
      const uint8_t *targetMac = (pairedModels != NULL &&
                                  activeModelIndex >= 0 &&
                                  activeModelIndex < pairedModelCount &&
                                  activeModelIndex < MAX_PAIRED_MODELS)
                                   ? pairedModels[activeModelIndex].macAddress
                                   : receiverMAC;

      bool validTarget = false;
      for (uint8_t i = 0; i < 6; ++i) {
        if (targetMac[i] != 0) {
          validTarget = true;
          break;
        }
      }
      if (validTarget) {
        uint8_t frame[96];
        size_t frameSize = 0;
        const uint32_t session = getRemotifySession();
        if (!activeRemotifyModelValid || session == 0) {
          record_live_control_send_result(ESP_ERR_INVALID_STATE);
        } else if (!remotify::encodeLiveControl(
                       frame, sizeof(frame), &frameSize, session,
                       liveData.sequence, liveData)) {
          record_live_control_send_result(ESP_ERR_INVALID_ARG);
        } else {
          esp_err_t sendResult = esp_now_send(targetMac, frame, frameSize);
          record_live_control_send_result(sendResult);
        }
      }
    }

    // 3. Frequenz-Monitoring fuer Core 0
    cycle_counter++;
    if (now - last_hz_check >= 1000) {
      core0_hz = (float)cycle_counter * 1000.0f / (now - last_hz_check);
      cycle_counter = 0;
      last_hz_check = now;
    }

    // 4. Wichtig: Rechenzeit fuer WiFi/ESP-NOW-Stack und Idle-Watchdog auf Core 0 freigeben
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}
#pragma endregion

#pragma region INITIALIZATION_AND_GETTERS
void init_core_tasks(void) {
  xTaskCreatePinnedToCore(
    core0_realtime_task,   // Task-Funktion
    "Core0_RT_Task",       // Task-Name
    4096,                  // Stack-Groesse in Bytes
    NULL,                  // Parameter
    2,                     // Prioritaet (ueber Idle, unter kritischen WiFi-Systemtasks)
    &core0TaskHandle,      // Task-Handle
    0                      // Exklusiv an Core 0 pinnen
  );

  if (SerialInterface::isModuleEnabled(SerialInterface::Module::Core)) {
  SerialInterface::printDebug(SerialInterface::Module::Core, "[SYSTEM] FreeRTOS Multi-Core-Trennung aktiv (Core 0: RT/RF | Core 1: LVGL/FS).");
  }
}

float get_core0_task_hz(void) {
  return core0_hz;
}
#pragma endregion
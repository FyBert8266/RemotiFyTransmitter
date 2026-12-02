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
#include "SerialInterface.h"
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

  int64_t pwm = 1500 + (encoder_steps * 20);
  if (pwm < 1000) pwm = 1000;
  if (pwm > 2000) pwm = 2000;
  return static_cast<uint16_t>(pwm);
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

      LiveControlMessage liveData;
      liveData.packetType = MSG_TYPE_LIVE_DATA;
      liveData.channelCount = localConfigCopy.channelCount;
      liveData.protocolVersion = LIVE_CONTROL_PROTOCOL_VERSION;
      liveData.sequence = ++liveSequence;
      const uint8_t rotary_hardware_ids[2] = {
        HARDWARE_INPUT_ANO1_ENCODER,
        HARDWARE_INPUT_ANO2_ENCODER
      };
      for (uint8_t encoder_index = 0; encoder_index < 2; encoder_index++) {
        int32_t delta = consume_hardware_encoder_delta(
            rotary_hardware_ids[encoder_index]);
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
      liveData.configFingerprint = cachedConfigFingerprint;

      for (int i = 0; i < localConfigCopy.channelCount && i < MAX_CHANNELS; i++) {
        uint8_t hw_id = localConfigCopy.channels[i].hardwareInputChannel;
        uint16_t raw_pwm = 1500;
        int8_t rotary_index = get_rotary_encoder_index(hw_id);

        if (get_analog_axis_index(hw_id) >= 0) {
          int16_t raw_val = read_hardware_raw(hw_id);
          uint8_t db = localConfigCopy.channels[i].deadband;
          raw_pwm = read_hardware_calibrated_pwm(hw_id, raw_val, db);
        } else if (rotary_index >= 0) {
          raw_pwm = get_rotary_channel_pwm(
              localConfigCopy.channels[i],
              rotary_encoder_steps[static_cast<uint8_t>(rotary_index)]);
        } else if (hw_id > 0 && hw_id < NUM_HARDWARE_INPUTS) {
          raw_pwm = read_hardware_raw(hw_id) != 0 ? 2000 : 1000;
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

        liveData.channelValues[i] = calculateProcessedChannelValue(localConfigCopy, i, raw_pwm);

        if (strcmp(localConfigCopy.channels[i].name, "WINCH") == 0 && is_winch_locked()) {
          liveData.channelValues[i] = 1500;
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
      if (validTarget && liveData.channelCount > 0 && liveData.channelCount <= MAX_CHANNELS) {
        esp_err_t sendResult = esp_now_send(targetMac, (uint8_t *)&liveData, sizeof(LiveControlMessage));
        record_live_control_send_result(sendResult);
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
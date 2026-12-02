/**
 * @file audio_module.cpp
 * @version 1.0.0
 * @brief Implementierung des Audio- und Buzzer-Subsystems mit PWM-Lautstaerkeregelung (v1.0.0).
 * @Version_info v1.0.0: Implementierung der Pin-Konfiguration (IO26 / IO4 low-active), Event-Filter und VRAM-Diagnose.
 */


#include <Arduino.h>
#include <esp_timer.h>
#include <math.h>
#include <lvgl.h>
#include "audio_module.h"
#include "SerialInterface.h"

// Interner Zustand
static bool audio_system_enabled = true;
static bool audio_output_ready = false;
static uint8_t audio_volume = AUDIO_VOLUME_DEFAULT;
static const uint8_t AUDIO_LEDC_CHANNEL = 5;
static const uint8_t AUDIO_LEDC_RESOLUTION = 8;
static esp_timer_handle_t audio_stop_timer = NULL;

static void stop_audio_output(void *arg) {
  (void)arg;
  ledcWrite(AUDIO_LEDC_CHANNEL, 0);
}

static uint32_t get_audio_duty(void) {
  // Convert the requested signal amplitude to PWM duty, whose RMS response is nonlinear.
  float amplitude = (float)audio_volume / AUDIO_VOLUME_MAX;
  float duty_fraction = (1.0f - sqrtf(1.0f - amplitude * amplitude)) * 0.5f;
  uint32_t duty = (uint32_t)lroundf(duty_fraction * 255.0f);
  return duty > 0 ? duty : 1;
}

/**
 * @brief Gibt den aktuellen VRAM-Speicherstatus von LVGL im seriellen Monitor aus.
 * @param tag Bezeichner fuer den Aufrufkontext.
 */
static void print_vram_status_audio(const char *tag) {
  if (SerialInterface::isModuleEnabled(SerialInterface::Module::Memory)) {
  lv_mem_monitor_t mon;
  lv_mem_monitor(&mon);
  SerialInterface::printDebug(SerialInterface::Module::Memory, "[VRAM DIAGNOSE] [%s] Speicherauslastung: %d%% | Gesamt: %d Bytes | Frei: %d Bytes\n",
                tag, (int)mon.used_pct, (int)mon.total_size, (int)mon.free_size);
  }
}

/**
 * @brief Initialisiert das Audio-Subsystem (Pins IO26 und IO4).
 */
void init_audio_module(void) {
  if (SerialInterface::isModuleEnabled(SerialInterface::Module::Audio)) {
  SerialInterface::printDebug(SerialInterface::Module::Audio, "[AUDIO] Initialisiere Audio-Subsystem...");
  }

  // IO4 als Ausgang fÃ¼r Audio-Enable konfigurieren
  pinMode(AUDIO_EN_PIN, OUTPUT);
  // Low-Level = Enable (wie gewÃ¼nscht: LOW schaltet den VerstÃ¤rker ein)
  digitalWrite(AUDIO_EN_PIN, LOW); 

  // Use variable LEDC duty to control the speaker's PWM signal amplitude.
  double pwm_frequency = ledcSetup(AUDIO_LEDC_CHANNEL, 1000,
                                   AUDIO_LEDC_RESOLUTION);
  esp_err_t timer_result = ESP_FAIL;
  if (pwm_frequency > 0.0) {
    ledcAttachPin(AUDIO_DAC_PIN, AUDIO_LEDC_CHANNEL);
    ledcWrite(AUDIO_LEDC_CHANNEL, 0);

    esp_timer_create_args_t timer_args = {};
    timer_args.callback = stop_audio_output;
    timer_args.name = "audio_stop";
    timer_result = esp_timer_create(&timer_args, &audio_stop_timer);
  }
  audio_output_ready = pwm_frequency > 0.0 && timer_result == ESP_OK;
  if (pwm_frequency <= 0.0) {
    SerialInterface::printError("[AUDIO][ERROR] LEDC-Ausgang konnte nicht initialisiert werden.");
  } else if (timer_result != ESP_OK) {
    SerialInterface::printError("[AUDIO][ERROR] Audio-Abschalttimer konnte nicht erstellt werden (Fehler %d).",
                                (int)timer_result);
  }

  if (audio_output_ready &&
      SerialInterface::isModuleEnabled(SerialInterface::Module::Audio)) {
  SerialInterface::printDebug(SerialInterface::Module::Audio, "[AUDIO] Audio-Modul betriebsbereit (DAC: IO26, Enable: IO4 [Low-Active]).");
  }

  print_vram_status_audio("INIT_AUDIO");
}

/**
 * @brief Schaltet das Audio-Subsystem via IO4 ein oder aus.
 * @param enable true fÃ¼r Aktivierung (LOW), false fÃ¼r Deaktivierung (HIGH).
 */
void set_audio_enabled(bool enable) {
  audio_system_enabled = enable;
  if (!enable && audio_output_ready) {
    esp_timer_stop(audio_stop_timer);
    ledcWrite(AUDIO_LEDC_CHANNEL, 0);
  }
  digitalWrite(AUDIO_EN_PIN, enable ? LOW : HIGH);
  
  if (SerialInterface::isModuleEnabled(SerialInterface::Module::Audio)) {
  SerialInterface::printDebug(SerialInterface::Module::Audio, "[AUDIO] Audio-Ausgabe ist nun %s.", enable ? "AKTIVIERT" : "DEAKTIVIERT");
  }
}

void set_audio_volume(uint8_t level) {
  if (level < AUDIO_VOLUME_MIN) level = AUDIO_VOLUME_MIN;
  if (level > AUDIO_VOLUME_MAX) level = AUDIO_VOLUME_MAX;
  audio_volume = level;
}

uint8_t get_audio_volume(void) {
  return audio_volume;
}

/**
 * @brief Spielt einen einfachen Ton Ã¼ber den DAC-Pin aus (oder erzeugt ein Audiosignal).
 * @param frequency Frequenz in Hz (simuliert/erzeugt).
 * @param duration_ms Dauer in Millisekunden.
 */
void play_tone(uint32_t frequency, uint32_t duration_ms) {
  if (!audio_system_enabled || !audio_output_ready || frequency == 0 ||
      duration_ms == 0) return;

  esp_timer_stop(audio_stop_timer);
  ledcWriteTone(AUDIO_LEDC_CHANNEL, frequency);
  ledcWrite(AUDIO_LEDC_CHANNEL, get_audio_duty());
  esp_err_t timer_result = esp_timer_start_once(
      audio_stop_timer, (uint64_t)duration_ms * 1000U);
  if (timer_result != ESP_OK) {
    ledcWrite(AUDIO_LEDC_CHANNEL, 0);
    SerialInterface::printError("[AUDIO][ERROR] Abschalttimer konnte nicht gestartet werden (Fehler %d).",
                                (int)timer_result);
  }
}

/**
 * @brief Triggert akustisches Feedback basierend auf System-Events.
 * @param event_id ID des Audio-Events (z.B. AUDIO_EVENT_MODEL_SWITCH).
 */
void trigger_audio_feedback(uint8_t event_id) {
  if (!audio_system_enabled) return;

  switch (event_id) {
    case AUDIO_EVENT_MODEL_SWITCH:
      play_tone(1200, 80);
      delay(90);
      play_tone(1800, 120);
      break;
    case AUDIO_EVENT_SWITCH:
      play_tone(1000, 50);
      break;
    case AUDIO_EVENT_CLICK:
      play_tone(800, 30);
      break;
    case AUDIO_EVENT_WARNING:
      play_tone(400, 200);
      delay(100);
      play_tone(400, 200);
      break;
    default:
      play_tone(1000, 40);
      break;
  }

  if (SerialInterface::isModuleEnabled(SerialInterface::Module::Audio)) {
  SerialInterface::printDebug(SerialInterface::Module::Audio, "[AUDIO] Feedback-Ton gespielt fuer Event: 0x%02X", event_id);
  }
}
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
#include "LittleFS.h"
#include "audio_module.h"
#include "espnow_comm.h"
#include "hardware_io.h"
#include "SerialInterface.h"

static const uint32_t AUDIO_SETTINGS_MAGIC = 0x41554431;
static const uint8_t AUDIO_SETTINGS_VERSION = 2;
static const char *AUDIO_SETTINGS_PATH = "/audio_settings.bin";
static const uint16_t ALL_FEEDBACK_FLAGS = 0x007F;
static const uint32_t TOUCH_BUTTON_SUPPRESSION_US = 120000;

struct __attribute__((packed)) PersistedAudioSettingsV1 {
  uint32_t magic;
  uint8_t version;
  uint8_t volume;
  uint8_t output_enabled;
  uint16_t feedback_flags;
};

struct __attribute__((packed)) PersistedAudioSettings {
  uint32_t magic;
  uint8_t version;
  uint8_t volume;
  uint8_t output_enabled;
  uint8_t feedback_volume_levels[7];
};

struct BatteryAlertState {
  uint8_t tier;
  bool pending_initial;
  uint32_t last_alarm_ms;
};

static bool audio_system_enabled = true;
static bool audio_output_ready = false;
static uint8_t audio_volume = AUDIO_VOLUME_DEFAULT;
static uint8_t feedback_volume_levels[7] = { 4, 19, 19, 19, 19, 19, 19 };
static const uint8_t AUDIO_LEDC_CHANNEL = 5;
static const uint8_t AUDIO_LEDC_RESOLUTION = 8;
static esp_timer_handle_t audio_stop_timer = NULL;
static esp_timer_handle_t touch_feedback_timer = NULL;
static esp_timer_handle_t audio_sequence_timer = NULL;
static uint32_t sequence_tone_frequency = 0;
static uint32_t sequence_tone_duration_ms = 0;
static uint8_t sequence_tone_volume = AUDIO_VOLUME_DEFAULT;
static BatteryAlertState sender_battery_alert = { 0, false, 0 };
static BatteryAlertState model_battery_alert = { 0, false, 0 };
static int8_t tracked_model_index = -1;
static bool model_link_state_initialized = false;
static bool tracked_model_connected = false;
static bool signal_lost_alarm_active = false;
static uint32_t last_signal_lost_alarm_ms = 0;
static uint32_t last_battery_sample_ms = 0;
static uint32_t last_encoder_feedback_ms = 0;
static uint32_t last_encoder_limit_feedback_ms = 0;

static int8_t feedback_index(AudioFeedbackCategory category) {
  switch (category) {
    case AudioFeedbackCategory::Touch: return 0;
    case AudioFeedbackCategory::TouchButton: return 1;
    case AudioFeedbackCategory::HardwareButton: return 2;
    case AudioFeedbackCategory::Encoder: return 3;
    case AudioFeedbackCategory::SettingsSaved: return 4;
    case AudioFeedbackCategory::ModelStatus: return 5;
    case AudioFeedbackCategory::BatteryWarning: return 6;
    default: return -1;
  }
}

static void play_tone_at_volume(uint32_t frequency, uint32_t duration_ms,
                                uint8_t volume);

static void stop_audio_output(void *arg) {
  (void)arg;
  ledcWrite(AUDIO_LEDC_CHANNEL, 0);
  digitalWrite(AUDIO_EN_PIN, HIGH);
}

static void touch_feedback_timer_cb(void *arg) {
  (void)arg;
  trigger_audio_feedback(AUDIO_EVENT_TOUCH);
}

static void audio_sequence_timer_cb(void *arg) {
  (void)arg;
  play_tone_at_volume(sequence_tone_frequency, sequence_tone_duration_ms,
                      sequence_tone_volume);
}

static void audio_touch_target_cb(lv_event_t *event) {
  if (lv_event_get_code(event) != LV_EVENT_PRESSED) return;
  if (!is_audio_feedback_enabled(AudioFeedbackCategory::TouchButton)) return;
  if (touch_feedback_timer != NULL) {
    esp_timer_stop(touch_feedback_timer);
  }
  trigger_audio_feedback(AUDIO_EVENT_TOUCH_BUTTON);
}

static uint32_t get_audio_duty(uint8_t level) {
  // Convert the requested signal amplitude to PWM duty, whose RMS response is nonlinear.
  float amplitude = (float)level / AUDIO_VOLUME_MAX;
  float duty_fraction = (1.0f - sqrtf(1.0f - amplitude * amplitude)) * 0.5f;
  uint32_t duty = (uint32_t)lroundf(duty_fraction * 255.0f);
  return duty > 0 ? duty : 1;
}

static void play_tone_at_volume(uint32_t frequency, uint32_t duration_ms,
                                uint8_t volume) {
  if (!audio_system_enabled || !audio_output_ready || frequency == 0 ||
      duration_ms == 0) return;

  if (volume < AUDIO_VOLUME_MIN) volume = AUDIO_VOLUME_MIN;
  if (volume > AUDIO_VOLUME_MAX) volume = AUDIO_VOLUME_MAX;
  esp_timer_stop(audio_stop_timer);
  ledcWriteTone(AUDIO_LEDC_CHANNEL, frequency);
  ledcWrite(AUDIO_LEDC_CHANNEL, get_audio_duty(volume));
  digitalWrite(AUDIO_EN_PIN, LOW);
  esp_err_t timer_result = esp_timer_start_once(
      audio_stop_timer, (uint64_t)duration_ms * 1000U);
  if (timer_result != ESP_OK) {
    ledcWrite(AUDIO_LEDC_CHANNEL, 0);
    digitalWrite(AUDIO_EN_PIN, HIGH);
    SerialInterface::printError("[AUDIO][ERROR] Abschalttimer konnte nicht gestartet werden (Fehler %d).",
                                (int)timer_result);
  }
}

static void play_tone_sequence(uint32_t first_frequency,
                               uint32_t second_frequency,
                               uint32_t duration_ms, uint32_t second_delay_ms,
                               uint8_t volume) {
  play_tone_at_volume(first_frequency, duration_ms, volume);
  if (audio_sequence_timer == NULL) {
    SerialInterface::printError("[AUDIO][ERROR] Tonfolge-Timer ist nicht verfuegbar.");
    return;
  }

  sequence_tone_frequency = second_frequency;
  sequence_tone_duration_ms = duration_ms;
  sequence_tone_volume = volume;
  esp_err_t timer_result = esp_timer_start_once(
      audio_sequence_timer, (uint64_t)second_delay_ms * 1000U);
  if (timer_result != ESP_OK) {
    SerialInterface::printError("[AUDIO][ERROR] Zweiter Ton der Tonfolge konnte nicht gestartet werden (Fehler %d).",
                                (int)timer_result);
  }
}

static bool persist_audio_settings(bool announce_saved) {
  PersistedAudioSettings settings = {
    AUDIO_SETTINGS_MAGIC,
    AUDIO_SETTINGS_VERSION,
    audio_volume,
    static_cast<uint8_t>(audio_system_enabled ? 1 : 0),
    {
      feedback_volume_levels[0], feedback_volume_levels[1],
      feedback_volume_levels[2], feedback_volume_levels[3],
      feedback_volume_levels[4], feedback_volume_levels[5],
      feedback_volume_levels[6]
    }
  };
  const char *temporary_path = "/audio_settings.tmp";
  LittleFS.remove(temporary_path);
  File file = LittleFS.open(temporary_path, FILE_WRITE);
  if (!file) {
    SerialInterface::printError("[AUDIO][ERROR] Audio-Einstellungen koennen nicht gespeichert werden.");
    return false;
  }

  size_t written = file.write((const uint8_t *)&settings, sizeof(settings));
  file.close();
  if (written != sizeof(settings) ||
      !LittleFS.rename(temporary_path, AUDIO_SETTINGS_PATH)) {
    LittleFS.remove(temporary_path);
    SerialInterface::printError("[AUDIO][ERROR] Audio-Einstellungen konnten nicht vollstaendig gespeichert werden.");
    return false;
  }

  if (announce_saved &&
      is_audio_feedback_enabled(AudioFeedbackCategory::SettingsSaved)) {
    trigger_audio_feedback(AUDIO_EVENT_SETTINGS_SAVED);
  }
  return true;
}

static void load_audio_settings(void) {
  if (!LittleFS.exists(AUDIO_SETTINGS_PATH)) {
    persist_audio_settings(false);
    return;
  }

  File file = LittleFS.open(AUDIO_SETTINGS_PATH, FILE_READ);
  if (!file) {
    SerialInterface::printError("[AUDIO][ERROR] Audio-Einstellungsdatei konnte nicht gelesen werden.");
    return;
  }

  size_t settings_size = file.size();
  if (settings_size == sizeof(PersistedAudioSettingsV1)) {
    PersistedAudioSettingsV1 legacy_settings;
    size_t bytes_read = file.read((uint8_t *)&legacy_settings,
                                  sizeof(legacy_settings));
    file.close();
    if (bytes_read != sizeof(legacy_settings) ||
        legacy_settings.magic != AUDIO_SETTINGS_MAGIC ||
        legacy_settings.version != 1 ||
        legacy_settings.volume < AUDIO_VOLUME_MIN ||
        legacy_settings.volume > AUDIO_VOLUME_MAX ||
        legacy_settings.output_enabled > 1 ||
        (legacy_settings.feedback_flags & ~ALL_FEEDBACK_FLAGS) != 0) {
      SerialInterface::printError("[AUDIO][ERROR] Audio-Einstellungsdatei ist ungueltig; Standardwerte werden verwendet.");
      persist_audio_settings(false);
      return;
    }

    audio_volume = legacy_settings.volume;
    audio_system_enabled = legacy_settings.output_enabled != 0;
    for (uint8_t i = 0; i < 7; i++) {
      bool enabled = (legacy_settings.feedback_flags & (1U << i)) != 0;
      feedback_volume_levels[i] = enabled
          ? (i == 0 ? 4 : AUDIO_FEEDBACK_VOLUME_MAX)
          : AUDIO_FEEDBACK_VOLUME_MIN;
    }
    persist_audio_settings(false);
    return;
  }

  PersistedAudioSettings settings;
  size_t bytes_read = file.read((uint8_t *)&settings, sizeof(settings));
  file.close();
  bool valid = settings_size == sizeof(settings) &&
               bytes_read == sizeof(settings) &&
               settings.magic == AUDIO_SETTINGS_MAGIC &&
               settings.version == AUDIO_SETTINGS_VERSION &&
               settings.volume >= AUDIO_VOLUME_MIN &&
               settings.volume <= AUDIO_VOLUME_MAX &&
               settings.output_enabled <= 1;
  for (uint8_t i = 0; valid && i < 7; i++) {
    valid = settings.feedback_volume_levels[i] <=
            AUDIO_FEEDBACK_VOLUME_MAX;
  }
  if (!valid) {
    SerialInterface::printError("[AUDIO][ERROR] Audio-Einstellungsdatei ist ungueltig; Standardwerte werden verwendet.");
    persist_audio_settings(false);
    return;
  }

  audio_volume = settings.volume;
  audio_system_enabled = settings.output_enabled != 0;
  for (uint8_t i = 0; i < 7; i++) {
    feedback_volume_levels[i] = settings.feedback_volume_levels[i];
  }
}

static uint8_t battery_tier(float percentage) {
  if (percentage <= 5.0f) return 3;
  if (percentage <= 10.0f) return 2;
  if (percentage <= 15.0f) return 1;
  return 0;
}

static bool battery_alert_due(BatteryAlertState &state, float percentage,
                              bool valid, uint32_t now_ms) {
  if (!valid) {
    state.tier = 0;
    state.pending_initial = false;
    return false;
  }

  uint8_t tier = battery_tier(percentage);
  if (tier != state.tier) {
    state.pending_initial = tier > state.tier;
    if (tier < state.tier) state.last_alarm_ms = now_ms;
    state.tier = tier;
  }
  if (tier == 0) return false;
  if (state.pending_initial) return true;
  if (tier == 1) return false;

  uint32_t repeat_ms = tier == 2 ? 5000U : 2000U;
  return now_ms - state.last_alarm_ms >= repeat_ms;
}

static void mark_battery_alert_played(BatteryAlertState &state,
                                      uint32_t now_ms) {
  state.pending_initial = false;
  state.last_alarm_ms = now_ms;
}

static uint8_t battery_event_for_tier(uint8_t tier) {
  if (tier == 3) return AUDIO_EVENT_BATTERY_5;
  if (tier == 2) return AUDIO_EVENT_BATTERY_10;
  return AUDIO_EVENT_BATTERY_15;
}

static bool has_audio_touch_callback(lv_obj_t *object) {
  uint32_t event_count = lv_obj_get_event_count(object);
  for (uint32_t i = 0; i < event_count; i++) {
    if (lv_event_dsc_get_cb(lv_obj_get_event_dsc(object, i)) ==
        audio_touch_target_cb) return true;
  }
  return false;
}

static void update_audio_touch_targets(lv_obj_t *object) {
  if (object == NULL || !lv_obj_is_valid(object)) return;

  bool is_button_or_switch =
      lv_obj_check_type(object, &lv_button_class) ||
      lv_obj_check_type(object, &lv_switch_class);
  if (is_button_or_switch && !has_audio_touch_callback(object)) {
    lv_obj_add_event_cb(object, audio_touch_target_cb, LV_EVENT_PRESSED, NULL);
  }

  uint32_t child_count = lv_obj_get_child_count(object);
  for (uint32_t i = 0; i < child_count; i++) {
    update_audio_touch_targets(lv_obj_get_child(object, (int32_t)i));
  }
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

  load_audio_settings();

  // IO4 als Ausgang fÃ¼r Audio-Enable konfigurieren
  pinMode(AUDIO_EN_PIN, OUTPUT);
  digitalWrite(AUDIO_EN_PIN, HIGH);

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

    timer_args.callback = touch_feedback_timer_cb;
    timer_args.name = "touch_feedback";
    if (esp_timer_create(&timer_args, &touch_feedback_timer) != ESP_OK) {
      SerialInterface::printError("[AUDIO][ERROR] Touch-Feedback-Timer konnte nicht erstellt werden.");
    }

    timer_args.callback = audio_sequence_timer_cb;
    timer_args.name = "audio_sequence";
    if (esp_timer_create(&timer_args, &audio_sequence_timer) != ESP_OK) {
      SerialInterface::printError("[AUDIO][ERROR] Tonfolge-Timer konnte nicht erstellt werden.");
    }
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
bool set_audio_enabled(bool enable) {
  audio_system_enabled = enable;
  if (!enable && audio_output_ready) {
    esp_timer_stop(audio_stop_timer);
    if (audio_sequence_timer != NULL) {
      esp_timer_stop(audio_sequence_timer);
    }
    ledcWrite(AUDIO_LEDC_CHANNEL, 0);
  }
  digitalWrite(AUDIO_EN_PIN, HIGH);

  if (SerialInterface::isModuleEnabled(SerialInterface::Module::Audio)) {
  SerialInterface::printDebug(SerialInterface::Module::Audio, "[AUDIO] Audio-Ausgabe ist nun %s.", enable ? "AKTIVIERT" : "DEAKTIVIERT");
  }
  return persist_audio_settings(true);
}

bool is_audio_enabled(void) {
  return audio_system_enabled;
}

void set_audio_volume(uint8_t level) {
  if (level < AUDIO_VOLUME_MIN) level = AUDIO_VOLUME_MIN;
  if (level > AUDIO_VOLUME_MAX) level = AUDIO_VOLUME_MAX;
  audio_volume = level;
}

uint8_t get_audio_volume(void) {
  return audio_volume;
}

bool set_audio_feedback_volume(AudioFeedbackCategory category,
                               uint8_t level) {
  int8_t index = feedback_index(category);
  if (index < 0 || level > AUDIO_FEEDBACK_VOLUME_MAX) {
    SerialInterface::printError("[AUDIO][ERROR] Audio-Feedback-Kategorie oder Lautstaerke ist ungueltig.");
    return false;
  }
  feedback_volume_levels[index] = level;
  return true;
}

uint8_t get_audio_feedback_volume(AudioFeedbackCategory category) {
  int8_t index = feedback_index(category);
  if (index < 0) {
    SerialInterface::printError("[AUDIO][ERROR] Unbekannte Audio-Feedback-Kategorie.");
    return AUDIO_FEEDBACK_VOLUME_MIN;
  }
  return feedback_volume_levels[index];
}

bool save_audio_settings(void) {
  return persist_audio_settings(true);
}

bool set_audio_feedback_enabled(AudioFeedbackCategory category, bool enable) {
  int8_t index = feedback_index(category);
  if (index < 0) {
    SerialInterface::printError("[AUDIO][ERROR] Unbekannte Audio-Feedback-Kategorie.");
    return false;
  }
  feedback_volume_levels[index] = enable
      ? AUDIO_FEEDBACK_VOLUME_MAX
      : AUDIO_FEEDBACK_VOLUME_MIN;
  return persist_audio_settings(true);
}

bool is_audio_feedback_enabled(AudioFeedbackCategory category) {
  int8_t index = feedback_index(category);
  return index >= 0 && feedback_volume_levels[index] > 0;
}

static uint8_t get_effective_feedback_volume(AudioFeedbackCategory category) {
  int8_t index = feedback_index(category);
  if (index < 0) return AUDIO_VOLUME_MIN;
  if (feedback_volume_levels[index] == AUDIO_FEEDBACK_VOLUME_MIN) return 0;
  uint16_t scaled_volume =
      (uint16_t)audio_volume * feedback_volume_levels[index];
  uint8_t effective_volume = (uint8_t)(
      (scaled_volume + AUDIO_FEEDBACK_VOLUME_MAX / 2) /
      AUDIO_FEEDBACK_VOLUME_MAX);
  return effective_volume > 0 ? effective_volume : AUDIO_VOLUME_MIN;
}

void queue_audio_touch_feedback(void) {
  if (!is_audio_feedback_enabled(AudioFeedbackCategory::Touch) ||
      touch_feedback_timer == NULL) return;

  esp_timer_stop(touch_feedback_timer);
  esp_err_t result = esp_timer_start_once(
      touch_feedback_timer, TOUCH_BUTTON_SUPPRESSION_US);
  if (result != ESP_OK) {
    SerialInterface::printError("[AUDIO][ERROR] Touch-Feedback konnte nicht vorgemerkt werden (Fehler %d).",
                                (int)result);
  }
}

void register_audio_touch_targets(lv_obj_t *root) {
  update_audio_touch_targets(root);
}

/**
 * @brief Spielt einen einfachen Ton ueber den PWM-Audioausgang.
 * @param frequency Frequenz in Hz (simuliert/erzeugt).
 * @param duration_ms Dauer in Millisekunden.
 */
void play_tone(uint32_t frequency, uint32_t duration_ms) {
  play_tone_at_volume(frequency, duration_ms, audio_volume);
}

/**
 * @brief Triggert akustisches Feedback basierend auf System-Events.
 * @param event_id ID des Audio-Events (z.B. AUDIO_EVENT_MODEL_SWITCH).
 */
void trigger_audio_feedback(uint8_t event_id, bool active, bool model_source) {
  AudioFeedbackCategory category;
  uint32_t frequency;
  uint32_t duration_ms;

  switch (event_id) {
    case AUDIO_EVENT_TOUCH:
      category = AudioFeedbackCategory::Touch;
      frequency = 180;
      duration_ms = 6;
      break;
    case AUDIO_EVENT_TOUCH_BUTTON:
    case AUDIO_EVENT_CLICK:
      category = AudioFeedbackCategory::TouchButton;
      frequency = 1100;
      duration_ms = 35;
      break;
    case AUDIO_EVENT_HARDWARE_BUTTON:
    case AUDIO_EVENT_SWITCH:
      category = AudioFeedbackCategory::HardwareButton;
      frequency = 1000;
      duration_ms = 40;
      break;
    case AUDIO_EVENT_HARDWARE_BUTTON_TOGGLE:
    case AUDIO_EVENT_HARDWARE_BUTTON_LATCHED:
      category = AudioFeedbackCategory::HardwareButton;
      frequency = 0;
      duration_ms = 45;
      break;
    case AUDIO_EVENT_ENCODER:
      category = AudioFeedbackCategory::Encoder;
      frequency = active ? 1700 : 950;
      duration_ms = 22;
      break;
    case AUDIO_EVENT_ENCODER_LIMIT:
      category = AudioFeedbackCategory::Encoder;
      frequency = 520;
      duration_ms = 45;
      break;
    case AUDIO_EVENT_SETTINGS_SAVED:
      category = AudioFeedbackCategory::SettingsSaved;
      frequency = 1850;
      duration_ms = 90;
      break;
    case AUDIO_EVENT_MODEL_CONNECTED:
    case AUDIO_EVENT_MODEL_DISCONNECTED:
    case AUDIO_EVENT_SIGNAL_LOST:
    case AUDIO_EVENT_WARNING:
      category = AudioFeedbackCategory::ModelStatus;
      frequency = event_id == AUDIO_EVENT_MODEL_CONNECTED ? 1550 :
                  event_id == AUDIO_EVENT_MODEL_DISCONNECTED ? 800 : 420;
      duration_ms = event_id == AUDIO_EVENT_SIGNAL_LOST ||
                    event_id == AUDIO_EVENT_WARNING ? 250 : 90;
      break;
    case AUDIO_EVENT_MODEL_SWITCH:
      category = AudioFeedbackCategory::ModelStatus;
      frequency = 1450;
      duration_ms = 100;
      break;
    case AUDIO_EVENT_BATTERY_15:
    case AUDIO_EVENT_BATTERY_10:
    case AUDIO_EVENT_BATTERY_5:
      category = AudioFeedbackCategory::BatteryWarning;
      frequency = event_id == AUDIO_EVENT_BATTERY_5 ? 420 :
                  event_id == AUDIO_EVENT_BATTERY_10 ? 680 : 1050;
      if (model_source) frequency += 120;
      duration_ms = event_id == AUDIO_EVENT_BATTERY_5 ? 220 : 140;
      break;
    default:
      return;
  }

  if (!audio_system_enabled) return;
  uint8_t category_volume = get_effective_feedback_volume(category);
  if (category_volume == 0) return;
  if (audio_sequence_timer != NULL) {
    esp_timer_stop(audio_sequence_timer);
  }
  if (event_id == AUDIO_EVENT_ENCODER) {
    uint32_t now_ms = millis();
    if (now_ms - last_encoder_feedback_ms < 60U) return;
    last_encoder_feedback_ms = now_ms;
  } else if (event_id == AUDIO_EVENT_ENCODER_LIMIT) {
    uint32_t now_ms = millis();
    if (now_ms - last_encoder_limit_feedback_ms < 60U) return;
    last_encoder_limit_feedback_ms = now_ms;
  }
  if (event_id == AUDIO_EVENT_HARDWARE_BUTTON_TOGGLE) {
    play_tone_sequence(active ? 700 : 1450, active ? 1450 : 700,
                       duration_ms, 80, category_volume);
  } else if (event_id == AUDIO_EVENT_HARDWARE_BUTTON_LATCHED) {
    play_tone_sequence(active ? 700 : 1450, active ? 1450 : 700,
                       duration_ms, 80, category_volume);
  } else {
    play_tone_at_volume(frequency, duration_ms, category_volume);
  }

  if (event_id != AUDIO_EVENT_ENCODER &&
      event_id != AUDIO_EVENT_ENCODER_LIMIT &&
      SerialInterface::isModuleEnabled(SerialInterface::Module::Audio)) {
    SerialInterface::printDebug(SerialInterface::Module::Audio,
                                "[AUDIO] Feedback 0x%02X bei Lautstaerke %u/20.",
                                event_id, (unsigned int)audio_volume);
  }
}

void update_audio_feedback(void) {
  uint32_t now_ms = millis();
  int8_t selected_model = activeModelIndex;
  bool selected = selected_model >= 0;
  bool connected = selected && hasTelemetry &&
                   (now_ms - lastTelemetryTime < 2000U);

  if (!model_link_state_initialized) {
    tracked_model_index = selected_model;
    model_link_state_initialized = true;
  } else if (selected_model != tracked_model_index) {
    if (tracked_model_connected) {
      trigger_audio_feedback(AUDIO_EVENT_MODEL_DISCONNECTED);
    }
    tracked_model_index = selected_model;
    tracked_model_connected = false;
    signal_lost_alarm_active = false;
  }

  if (selected && connected && !tracked_model_connected) {
    trigger_audio_feedback(AUDIO_EVENT_MODEL_CONNECTED);
    tracked_model_connected = true;
    signal_lost_alarm_active = false;
  } else if (selected && !connected && tracked_model_connected) {
    tracked_model_connected = false;
    signal_lost_alarm_active = true;
    last_signal_lost_alarm_ms = now_ms - 500U;
  }

  if (!selected) {
    tracked_model_connected = false;
    signal_lost_alarm_active = false;
  }
  if (signal_lost_alarm_active &&
      now_ms - last_signal_lost_alarm_ms >= 500U) {
    trigger_audio_feedback(AUDIO_EVENT_SIGNAL_LOST);
    last_signal_lost_alarm_ms = now_ms;
  }

  if (now_ms - last_battery_sample_ms < 1000U) return;
  last_battery_sample_ms = now_ms;

  float sender_voltage = get_battery_voltage();
  float sender_percentage = get_battery_percentage();
  bool sender_valid = sender_voltage > 0.0f && isfinite(sender_percentage) &&
                      sender_percentage > 0.0f && sender_percentage <= 100.0f;
  bool model_valid = connected && incomingTelemetry.liveDataReceived &&
                     isfinite(incomingTelemetry.percent) &&
                     incomingTelemetry.percent > 0.0f &&
                     incomingTelemetry.percent <= 100.0f;

  bool sender_due = battery_alert_due(sender_battery_alert,
                                      sender_percentage, sender_valid, now_ms);
  bool model_due = battery_alert_due(model_battery_alert,
                                     incomingTelemetry.percent, model_valid,
                                     now_ms);
  if (!sender_due && !model_due) return;

  BatteryAlertState *selected_alert = sender_due ? &sender_battery_alert
                                                  : &model_battery_alert;
  bool model_source = !sender_due;
  if (sender_due && model_due &&
      model_battery_alert.tier > sender_battery_alert.tier) {
    selected_alert = &model_battery_alert;
    model_source = true;
  }
  trigger_audio_feedback(battery_event_for_tier(selected_alert->tier), true,
                         model_source);
  mark_battery_alert_played(*selected_alert, now_ms);
}
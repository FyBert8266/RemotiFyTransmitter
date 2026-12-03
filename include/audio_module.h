#ifndef AUDIO_MODULE_H
#define AUDIO_MODULE_H

/**
 * @file audio_module.h
 * @version 1.0.0
 * @brief Audio- und Buzzer-Steuerung mit Lautstaerke- und Feedback-Einstellungen.
 * @Version_info v1.0.0: Initiale Erstellung des Audio-Moduls mit Hardware-Pins und Event-Tönen.
 */

#include <Arduino.h>
#include <lvgl.h>

// Pin-Definitionen laut Hardware-Vorgabe
#define AUDIO_DAC_PIN    26  // Audio PWM output (GPIO26 also supports DAC)
#define AUDIO_EN_PIN     4   // Audio Enable (Low-Level aktiv)
#define AUDIO_VOLUME_MIN 1
#define AUDIO_VOLUME_MAX 20
#define AUDIO_VOLUME_DEFAULT 10
#define AUDIO_FEEDBACK_VOLUME_MIN 0
#define AUDIO_FEEDBACK_VOLUME_MAX 19

// Audio Event IDs für akustisches Feedback
#define AUDIO_EVENT_MODEL_SWITCH 0x01
#define AUDIO_EVENT_SWITCH       0x02
#define AUDIO_EVENT_CLICK        0x03
#define AUDIO_EVENT_WARNING      0x04
#define AUDIO_EVENT_TOUCH        0x05
#define AUDIO_EVENT_TOUCH_BUTTON 0x06
#define AUDIO_EVENT_HARDWARE_BUTTON 0x07
#define AUDIO_EVENT_ENCODER      0x08
#define AUDIO_EVENT_SETTINGS_SAVED 0x09
#define AUDIO_EVENT_MODEL_CONNECTED 0x0A
#define AUDIO_EVENT_MODEL_DISCONNECTED 0x0B
#define AUDIO_EVENT_SIGNAL_LOST  0x0C
#define AUDIO_EVENT_BATTERY_15   0x0D
#define AUDIO_EVENT_BATTERY_10   0x0E
#define AUDIO_EVENT_BATTERY_5    0x0F
#define AUDIO_EVENT_HARDWARE_BUTTON_TOGGLE 0x10
#define AUDIO_EVENT_HARDWARE_BUTTON_LATCHED 0x11
#define AUDIO_EVENT_ENCODER_LIMIT 0x12

enum class AudioFeedbackCategory : uint16_t {
  Touch = 1U << 0,
  TouchButton = 1U << 1,
  HardwareButton = 1U << 2,
  Encoder = 1U << 3,
  SettingsSaved = 1U << 4,
  ModelStatus = 1U << 5,
  BatteryWarning = 1U << 6
};

// Funktionsprototypen
void init_audio_module(void);
bool set_audio_enabled(bool enable);
bool is_audio_enabled(void);
// Sets the speaker output level, clamped to AUDIO_VOLUME_MIN..AUDIO_VOLUME_MAX.
void set_audio_volume(uint8_t level);
// Returns the current speaker output level.
uint8_t get_audio_volume(void);
bool save_audio_settings(void);
// Sets a category level from 0 (muted) to AUDIO_FEEDBACK_VOLUME_MAX.
bool set_audio_feedback_volume(AudioFeedbackCategory category, uint8_t level);
// Returns a category level, or 0 for an unknown category.
uint8_t get_audio_feedback_volume(AudioFeedbackCategory category);
// Compatibility helpers for callers that need binary category enablement.
bool set_audio_feedback_enabled(AudioFeedbackCategory category, bool enable);
// Returns whether the category level is non-zero.
bool is_audio_feedback_enabled(AudioFeedbackCategory category);
void trigger_audio_feedback(uint8_t event_id, bool active = true,
                            bool model_source = false);
void queue_audio_touch_feedback(void);
void register_audio_touch_targets(lv_obj_t *root);
void update_audio_feedback(void);
void play_tone(uint32_t frequency, uint32_t duration_ms);

#endif // AUDIO_MODULE_H
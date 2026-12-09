/**
 * @file models_page.cpp
 * @version 1.2.0
 * @brief Implementierung des Haupt-Tabs "Modelle" mit Speichern-Button je Modellzeile
 *        (nur aktiv bei ungespeicherten Aenderungen an pairedModels[idx].config) und
 *        Verwaltung/Priorisierung gepairter Empfaenger.
 * @Version_info v1.2.0: Zusaetzlichen Speichern-Button in jedem Listeneintrag ergaenzt, der nur
 *               aktiv ist, wenn ungespeicherte Aenderungen (is_paired_model_config_dirty) vorliegen;
 *               beim Auswaehlen eines Modells wird request_model_switch_with_guard() genutzt.
 *               v1.1.1: Ergaenzung lueckenloser Doxygen- und Zeilenkommentare.
 */


#include <Arduino.h>
#include <lvgl.h>
#include <esp_wifi.h>
#include "models_page.h"
#include "model_page.h"
#include "pairing_manager.h"
#include "espnow_comm.h"
#include "SerialInterface.h"
#include "audio_module.h"

#pragma region GLOBALS_AND_STATICS
/** @brief Zeiger auf das uebergeordnete Tab-Container-Objekt der Modellseite. */
static lv_obj_t *tab_models_container = NULL;

/** @brief Label-Objekt zur dynamischen Anzeige des aktuellen Pairing-Status und der Restlaufzeit. */
static lv_obj_t *lbl_pairing_status = NULL;

/** @brief Button-Objekt zum manuellen Starten des 30-sekundaeren Pairing-Fensters. */
static lv_obj_t *btn_start_pairing = NULL;
static lv_obj_t *btn_edit_model = NULL;
static lv_obj_t *btn_model_access = NULL;
static lv_obj_t *remotify_access_popup = NULL;
static lv_obj_t *remotify_access_status = NULL;
static lv_obj_t *remotify_editor = NULL;
static lv_obj_t *remotify_editor_tabview = NULL;
static lv_obj_t *remotify_editor_tab_model = NULL;
static lv_obj_t *remotify_editor_tab_channels = NULL;
static lv_obj_t *remotify_editor_summary = NULL;
static lv_obj_t *remotify_editor_channel = NULL;
static lv_obj_t *remotify_editor_field = NULL;
static lv_obj_t *remotify_editor_state = NULL;
static lv_obj_t *remotify_editor_value = NULL;
static lv_obj_t *remotify_editor_status = NULL;
static lv_obj_t *remotify_editor_keyboard = NULL;
static lv_obj_t *remotify_editor_lock_button = NULL;
static lv_obj_t *remotify_editor_reserve_button = NULL;
static uint8_t remotifyEditorLocalMac[6] = {0};
static bool remotifyEditorLocalMacValid = false;
static remotify::OperationResult remotifyEditorDisplayedResult =
    remotify::OperationResult::Invalid;
static remotify::OperationResult remotifyAccessDisplayedResult =
    remotify::OperationResult::Invalid;

/** @brief Scrollbarer Container zur Aufnahme der dynamischen Liste aller gepairten Modelle. */
static lv_obj_t *list_models_cont = NULL;

// Externe Referenzen auf den globalen Zustand aus espnow_comm.h und pairing_manager.h
extern PairedModelInfo *pairedModels;
extern int8_t pairedModelCount;
extern unsigned long pairingWindowStartTime; // Startzeitpunkt (Millis) des aktiven Pairing-Fensters
#pragma endregion

#pragma region PROTOTYPES
static void print_vram_status_models(const char *tag);
static void start_pairing_btn_cb(lv_event_t *e);
static void remotify_edit_model_btn_cb(lv_event_t *e);
static void remotify_model_access_btn_cb(lv_event_t *e);
static void remotify_editor_apply_cb(lv_event_t *e);
static void remotify_editor_access_cb(lv_event_t *e);
static void remotify_editor_close_cb(lv_event_t *e);
static void remotify_editor_value_focus_cb(lv_event_t *e);
static void remotify_editor_keyboard_cb(lv_event_t *e);
static void update_remotify_editor_summary(void);
static uint16_t get_remotify_field_lock_bit(uint8_t fieldId);
static void model_save_row_btn_cb(lv_event_t *e);
static void model_select_row_cb(lv_event_t *e);
static void model_up_btn_cb(lv_event_t *e);
static void model_down_btn_cb(lv_event_t *e);
static void model_delete_btn_cb(lv_event_t *e);
void refresh_models_list_ui(void);
#pragma endregion

#pragma region INTERNAL_HELPERS
/**
 * @brief Interne Diagnosefunktion zur Ueberwachung des LVGL VRAM-Speichers.
 * @param tag Bezeichner fuer den Aufrufkontext.
 */
static void print_vram_status_models(const char *tag) {
  if (SerialInterface::isModuleEnabled(SerialInterface::Module::Memory)) {
  lv_mem_monitor_t mon;
  lv_mem_monitor(&mon);
  SerialInterface::printDebug(SerialInterface::Module::Memory, "[VRAM DIAGNOSE] [%s] Auslastung: %d%% | Groesster freier Block: %u Bytes\n",
                tag, (int)mon.used_pct, (unsigned int)mon.free_biggest_size);
  }
}
#pragma endregion

#pragma region PAGE_BUILDER
/**
 * @brief Erstellt die gesamte grafische UI-Struktur des Modell-Tabs (Grid, Header, Listencontainer).
 * @param parent_tab Zeiger auf den uebergeordneten Tab-Container.
 */
void build_models_page(lv_obj_t *parent_tab) {
  // SCHRITT 1: Basissetting des Container-Tabs anwenden
  tab_models_container = parent_tab;
  lv_obj_set_scrollable(tab_models_container, false);
  lv_obj_set_style_pad_all(tab_models_container, 4, 0);
  lv_obj_set_style_border_width(tab_models_container, 0, 0);

  static int32_t col_dsc[] = { LV_GRID_FR(1), LV_GRID_TEMPLATE_LAST };
  static int32_t row_dsc[] = { 45, LV_GRID_FR(1), LV_GRID_TEMPLATE_LAST };
  lv_obj_set_grid_dsc_array(tab_models_container, col_dsc, row_dsc);

  // SCHRITT 2: Obere Aktionsleiste (Pairing-Startbutton und Statuslabel) erstellen
  lv_obj_t *header_cont = lv_obj_create(tab_models_container);
  lv_obj_set_grid_cell(header_cont, LV_GRID_ALIGN_STRETCH, 0, 1, LV_GRID_ALIGN_STRETCH, 0, 1);
  lv_obj_set_flex_flow(header_cont, LV_FLEX_FLOW_ROW);
  lv_obj_set_flex_align(header_cont, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
  lv_obj_set_style_pad_all(header_cont, 4, 0);
  lv_obj_set_style_bg_color(header_cont, lv_palette_darken(LV_PALETTE_GREY, 4), 0);
  lv_obj_set_scrollable(header_cont, false);

  btn_start_pairing = lv_button_create(header_cont);
  lv_obj_set_size(btn_start_pairing, 135, 32);
  lv_obj_set_style_bg_color(btn_start_pairing, lv_palette_main(LV_PALETTE_BLUE), 0);
  lv_obj_add_event_cb(btn_start_pairing, start_pairing_btn_cb, LV_EVENT_CLICKED, NULL);

  lv_obj_t *lbl_btn = lv_label_create(btn_start_pairing);
  lv_label_set_text(lbl_btn, LV_SYMBOL_WIFI " Pairing (30s)");
  lv_obj_center(lbl_btn);

  lbl_pairing_status = lv_label_create(header_cont);
  lv_label_set_text(lbl_pairing_status, "Bereit");
  lv_obj_set_style_text_color(lbl_pairing_status, lv_color_white(), 0);

  btn_edit_model = lv_button_create(header_cont);
  lv_obj_set_size(btn_edit_model, 105, 32);
  lv_obj_add_state(btn_edit_model, LV_STATE_DISABLED);
  lv_obj_add_event_cb(btn_edit_model, remotify_edit_model_btn_cb,
                      LV_EVENT_CLICKED, NULL);
  lv_obj_t *lbl_edit_model = lv_label_create(btn_edit_model);
  lv_label_set_text(lbl_edit_model, "Bearbeiten");
  lv_obj_center(lbl_edit_model);

  btn_model_access = lv_button_create(header_cont);
  lv_obj_set_size(btn_model_access, 88, 32);
  lv_obj_add_state(btn_model_access, LV_STATE_DISABLED);
  lv_obj_add_event_cb(btn_model_access, remotify_model_access_btn_cb,
                      LV_EVENT_CLICKED, NULL);
  lv_obj_t *lbl_model_access = lv_label_create(btn_model_access);
  lv_label_set_text(lbl_model_access, "Zugriff");
  lv_obj_center(lbl_model_access);

  // SCHRITT 3: Unterer Bereich (Scrollbare Liste der gepairten Modelle) erstellen
  list_models_cont = lv_obj_create(tab_models_container);
  lv_obj_set_grid_cell(list_models_cont, LV_GRID_ALIGN_STRETCH, 0, 1, LV_GRID_ALIGN_STRETCH, 1, 1);
  lv_obj_set_flex_flow(list_models_cont, LV_FLEX_FLOW_COLUMN);
  lv_obj_set_style_pad_all(list_models_cont, 4, 0);
  lv_obj_set_style_pad_row(list_models_cont, 6, 0);
  lv_obj_set_scrollable(list_models_cont, true);

  refresh_models_list_ui();
  update_models_page_ui();
  refresh_models_tab_star_indicator();
  print_vram_status_models("BUILD_MODELS_PAGE");
}
#pragma endregion

#pragma region UI_REFRESH_AND_CALLBACKS
/**
 * @brief Aktualisiert die Liste der gepairten Modelle auf der UI strikt sortiert nach sortOrder.
 */
void refresh_models_list_ui(void) {
  // SCHRITT 1: Basisschutz - Pruefen, ob der Container gueltig ist.
  if (!list_models_cont || !lv_obj_is_valid(list_models_cont)) return;

  // Vorhandene Listeneintraege vollstaendig bereinigen
  lv_obj_clean(list_models_cont);

  // SCHRITT 2: Erfasse alle gueltigen Indizes und sortiere sie nach sortOrder aufsteigend
  int sortedIndices[MAX_PAIRED_MODELS];
  int activeCount = 0;

  for (int i = 0; i < MAX_PAIRED_MODELS; i++) {
    if (pairedModels[i].isPaired) {
      sortedIndices[activeCount++] = i;
    }
  }

  // Bubble-Sort Algorithmus zur Sortierung nach Prioritaet (sortOrder)
  for (int i = 0; i < activeCount - 1; i++) {
    for (int j = i + 1; j < activeCount; j++) {
      if (pairedModels[sortedIndices[j]].sortOrder < pairedModels[sortedIndices[i]].sortOrder) {
        int temp = sortedIndices[i];
        sortedIndices[i] = sortedIndices[j];
        sortedIndices[j] = temp;
      }
    }
  }

  // SCHRITT 3: Erstelle fuer jedes sortierte Modell eine grafische UI-Zeile
  for (int slot = 0; slot < activeCount; slot++) {
    int i = sortedIndices[slot];
    bool row_dirty = is_paired_model_config_dirty(i);

    lv_obj_t *item_row = lv_obj_create(list_models_cont);
    lv_obj_set_size(item_row, LV_PCT(100), 45);
    lv_obj_set_flex_flow(item_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(item_row, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_all(item_row, 2, 0);
    lv_obj_set_style_border_width(item_row, 0, 0);
    lv_obj_set_style_bg_color(item_row, lv_color_hex(0x222222), 0);
    lv_obj_set_scrollable(item_row, false);
    lv_obj_add_event_cb(item_row, model_select_row_cb, LV_EVENT_CLICKED, (void*)(intptr_t)i);

    // Formatierter Text mit Prioritaet, Modellname, Dirty-Stern und MAC-Adresse
    char info_buf[104];
    const char *display_name = pairedModels[i].config.modelName[0] != '\0'
                                 ? pairedModels[i].config.modelName
                                 : pairedModels[i].modelName;
    snprintf(info_buf, sizeof(info_buf), "[Prio %d] %s%s\nMAC: %02X:%02X:%02X:%02X:%02X:%02X",
             slot + 1,
             display_name,
             row_dirty ? " *" : "",
             pairedModels[i].macAddress[0], pairedModels[i].macAddress[1],
             pairedModels[i].macAddress[2], pairedModels[i].macAddress[3],
             pairedModels[i].macAddress[4], pairedModels[i].macAddress[5]);

    lv_obj_t *lbl_item = lv_label_create(item_row);
    lv_label_set_text(lbl_item, info_buf);
    lv_obj_set_width(lbl_item, 220);
    lv_obj_set_style_text_font(lbl_item, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(lbl_item, lv_color_white(), 0);

    // Container fuer die Aktions-Buttons rechts (Speichern, Hoch, Runter, Loeschen)
    lv_obj_t *btn_group = lv_obj_create(item_row);
    lv_obj_set_size(btn_group, 128, 38);
    lv_obj_set_flex_flow(btn_group, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(btn_group, LV_FLEX_ALIGN_SPACE_EVENLY, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_all(btn_group, 0, 0);
    lv_obj_set_style_pad_column(btn_group, 2, 0);
    lv_obj_set_style_border_width(btn_group, 0, 0);
    lv_obj_set_style_bg_opa(btn_group, LV_OPA_TRANSP, 0);
    lv_obj_set_scrollable(btn_group, false);

    // Button: Speichern (nur aktiv, wenn ungespeicherte Aenderungen an pairedModels[i].config vorliegen)
    lv_obj_t *btn_save_row = lv_button_create(btn_group);
    lv_obj_set_size(btn_save_row, 28, 30);
    lv_obj_add_event_cb(btn_save_row, model_save_row_btn_cb, LV_EVENT_CLICKED, (void*)(intptr_t)i);
    if (row_dirty) {
      lv_obj_clear_state(btn_save_row, LV_STATE_DISABLED);
      lv_obj_set_style_bg_color(btn_save_row, lv_palette_main(LV_PALETTE_GREEN), 0);
    } else {
      lv_obj_add_state(btn_save_row, LV_STATE_DISABLED);
      lv_obj_set_style_bg_color(btn_save_row, lv_palette_main(LV_PALETTE_GREY), 0);
    }
    lv_obj_t *lbl_save_row = lv_label_create(btn_save_row);
    lv_label_set_text(lbl_save_row, LV_SYMBOL_SAVE);
    lv_obj_center(lbl_save_row);

    // Button: Prio Hoch (nach oben verschieben)
    lv_obj_t *btn_up = lv_button_create(btn_group);
    lv_obj_set_size(btn_up, 28, 30);
    lv_obj_add_event_cb(btn_up, model_up_btn_cb, LV_EVENT_CLICKED, (void*)(intptr_t)i);
    lv_obj_t *lbl_up = lv_label_create(btn_up);
    lv_label_set_text(lbl_up, LV_SYMBOL_UP);
    lv_obj_center(lbl_up);

    // Button: Prio Runter (nach unten verschieben)
    lv_obj_t *btn_down = lv_button_create(btn_group);
    lv_obj_set_size(btn_down, 28, 30);
    lv_obj_add_event_cb(btn_down, model_down_btn_cb, LV_EVENT_CLICKED, (void*)(intptr_t)i);
    lv_obj_t *lbl_down = lv_label_create(btn_down);
    lv_label_set_text(lbl_down, LV_SYMBOL_DOWN);
    lv_obj_center(lbl_down);

    // Button: Loeschen (Modell aus der Kopplung entfernen)
    lv_obj_t *btn_del = lv_button_create(btn_group);
    lv_obj_set_size(btn_del, 28, 30);
    lv_obj_set_style_bg_color(btn_del, lv_palette_main(LV_PALETTE_RED), 0);
    lv_obj_add_event_cb(btn_del, model_delete_btn_cb, LV_EVENT_CLICKED, (void*)(intptr_t)i);
    lv_obj_t *lbl_del = lv_label_create(btn_del);
    lv_label_set_text(lbl_del, LV_SYMBOL_TRASH);
    lv_obj_center(lbl_del);
  }
}

/**
 * @brief Event-Callback zum Speichern ungespeicherter Aenderungen an pairedModels[idx].config.
 * @param e Zeiger auf das LVGL-Ereignis.
 */
static void model_save_row_btn_cb(lv_event_t *e) {
  int idx = (int)(intptr_t)lv_event_get_user_data(e);
  if (!is_paired_model_config_dirty(idx)) return;
  save_paired_model_config_by_index(idx);
}

/**
 * @brief Event-Callback beim Klick auf einen Modell-Listeneintrag (Modellwechsel mit Guard).
 * @param e Zeiger auf das LVGL-Ereignis.
 */
static void model_select_row_cb(lv_event_t *e) {
  lv_obj_t *target = (lv_obj_t *)lv_event_get_target(e);
  if (lv_obj_check_type(target, &lv_button_class)) return;
  int idx = (int)(intptr_t)lv_event_get_user_data(e);
  request_model_switch_with_guard(idx);
}

/**
 * @brief Event-Callback zum Starten des 30-sekundaeren Pairing-Fensters.
 * @param e Zeiger auf das LVGL-Ereignis.
 */
static void start_pairing_btn_cb(lv_event_t *e) {
  start_pairing_window();
}

/**
 * @brief Event-Callback zum Erhoehen der Prioritaet (Modell in der Liste nach oben bewegen).
 * @param e Zeiger auf das LVGL-Ereignis.
 */
static void model_up_btn_cb(lv_event_t *e) {
  int idx = (int)(intptr_t)lv_event_get_user_data(e);
  move_paired_model_order(idx, -1);
  refresh_models_list_ui();
}

/**
 * @brief Event-Callback zum Verringern der Prioritaet (Modell in der Liste nach unten bewegen).
 * @param e Zeiger auf das LVGL-Ereignis.
 */
static void model_down_btn_cb(lv_event_t *e) {
  int idx = (int)(intptr_t)lv_event_get_user_data(e);
  move_paired_model_order(idx, +1);
  refresh_models_list_ui();
}

/**
 * @brief Event-Callback zum Loeschen eines gekoppelten Modells.
 * @param e Zeiger auf das LVGL-Ereignis.
 */
static void model_delete_btn_cb(lv_event_t *e) {
  int idx = (int)(intptr_t)lv_event_get_user_data(e);
  delete_paired_model(idx);
  mark_paired_model_config_dirty(idx, false);
  refresh_models_list_ui();
}

static uint16_t get_remotify_field_lock_bit(uint8_t fieldId) {
  switch (static_cast<remotify::ModelField>(fieldId)) {
    case remotify::ModelField::Active: return remotify::LockActive;
    case remotify::ModelField::Role: return remotify::LockRole;
    case remotify::ModelField::Type: return remotify::LockType;
    case remotify::ModelField::ConstrainMin:
      return remotify::LockConstrainMin;
    case remotify::ModelField::ConstrainMax:
      return remotify::LockConstrainMax;
    case remotify::ModelField::CenterOffset:
      return remotify::LockCenterOffset;
    case remotify::ModelField::FailsafeMode:
      return remotify::LockFailsafeMode;
    case remotify::ModelField::FailsafeValue:
      return remotify::LockFailsafeValue;
    case remotify::ModelField::StateCount: return remotify::LockStateCount;
    case remotify::ModelField::StateName: return remotify::LockStateNames;
    case remotify::ModelField::ModelName:
    default: return 0;
  }
}

static void format_remotify_locks(uint16_t mask, char *out,
                                  size_t capacity) {
  if (!out || capacity == 0) return;
  out[0] = '\0';
  struct LockLabel {
    uint16_t bit;
    const char *name;
  };
  static const LockLabel labels[] = {
      {remotify::LockActive, "Aktiv"},
      {remotify::LockRole, "Rolle"},
      {remotify::LockType, "Typ"},
      {remotify::LockConstrainMin, "Min"},
      {remotify::LockConstrainMax, "Max"},
      {remotify::LockCenterOffset, "Center"},
      {remotify::LockFailsafeMode, "FS-Modus"},
      {remotify::LockFailsafeValue, "FS-PWM"},
      {remotify::LockStateCount, "States"},
      {remotify::LockStateNames, "State"},
  };
  size_t used = 0;
  for (const LockLabel &label : labels) {
    if ((mask & label.bit) == 0U) continue;
    const int written = snprintf(out + used, capacity - used, "%s%s",
                                 used == 0 ? "" : ",", label.name);
    if (written <= 0 || static_cast<size_t>(written) >= capacity - used) {
      out[capacity - 1U] = '\0';
      return;
    }
    used += static_cast<size_t>(written);
  }
  if (used == 0) {
    snprintf(out, capacity, "-");
  }
}

static void update_remotify_editor_summary(void) {
  if (!remotify_editor_summary || !lv_obj_is_valid(remotify_editor_summary) ||
      !activeRemotifyModel) {
    return;
  }
  char summary[24U * 96U + 96U];
  const bool modelNameLocked =
      (activeRemotifyModel->modelLockedFields &
       remotify::LockModelName) != 0U;
  const int headerWritten = snprintf(
      summary, sizeof(summary), "MODEL name=%s def=%u reserved=%u\n",
      modelNameLocked ? "gesperrt" : "frei",
      static_cast<unsigned>(activeRemotifyModel->modelDefinitionLocked),
      static_cast<unsigned>(activeRemotifyModel->reserved));
  size_t used = headerWritten > 0 ? static_cast<size_t>(headerWritten) : 0U;
  for (uint8_t i = 0; i < remotify::kChannelCount; ++i) {
    const remotify::ChannelDefinition &channel =
        activeRemotifyModel->channels[i];
    if (!channel.active && channel.role == remotify::ChannelRole::NONE) {
      continue;
    }
    char lockNames[64];
    format_remotify_locks(channel.otaLockedFields, lockNames,
                          sizeof(lockNames));
    const int written = snprintf(
        summary + used, sizeof(summary) - used,
        "CH%02u %s R%u T%u locks=%s%s",
        static_cast<unsigned>(channel.channelId),
        channel.active ? "ON" : "OFF",
        static_cast<unsigned>(channel.role),
        static_cast<unsigned>(channel.type),
        lockNames,
        i + 1U == remotify::kChannelCount ? "" : "\n");
    if (written <= 0 ||
        static_cast<size_t>(written) >= sizeof(summary) - used) {
      break;
    }
    used += static_cast<size_t>(written);
  }
  summary[used] = '\0';
  lv_label_set_text(remotify_editor_summary, summary);

  if (remotify_editor_lock_button &&
      lv_obj_is_valid(remotify_editor_lock_button)) {
    lv_obj_t *label = lv_obj_get_child(remotify_editor_lock_button, 0);
    if (label && lv_obj_is_valid(label)) {
      const bool owned = activeRemotifyModel->modelDefinitionLocked &&
          remotifyEditorLocalMacValid &&
          memcmp(activeRemotifyModel->ownerMac, remotifyEditorLocalMac, 6) == 0;
      lv_label_set_text(label, owned ? "Definition entsperren" :
          (activeRemotifyModel->modelDefinitionLocked
               ? "Von anderem Sender gesperrt" : "Definition sperren"));
    }
  }
  if (remotify_editor_reserve_button &&
      lv_obj_is_valid(remotify_editor_reserve_button)) {
    lv_obj_t *label = lv_obj_get_child(remotify_editor_reserve_button, 0);
    if (label && lv_obj_is_valid(label)) {
      const bool owned = activeRemotifyModel->reserved &&
          remotifyEditorLocalMacValid &&
          memcmp(activeRemotifyModel->reservedOwnerMac,
                 remotifyEditorLocalMac, 6) == 0;
      lv_label_set_text(label, owned ? "Reservierung loesen" :
          (activeRemotifyModel->reserved
               ? "Von anderem Sender reserviert" : "Modell reservieren"));
    }
  }
}

static void remotify_editor_close_cb(lv_event_t *e) {
  (void)e;
  if (remotify_editor_keyboard && lv_obj_is_valid(remotify_editor_keyboard)) {
    lv_obj_delete(remotify_editor_keyboard);
  }
  if (remotify_editor && lv_obj_is_valid(remotify_editor)) {
    lv_obj_delete(remotify_editor);
  }
  remotify_editor = NULL;
  remotify_editor_tabview = NULL;
  remotify_editor_tab_model = NULL;
  remotify_editor_tab_channels = NULL;
  remotify_editor_summary = NULL;
  remotify_editor_channel = NULL;
  remotify_editor_field = NULL;
  remotify_editor_state = NULL;
  remotify_editor_value = NULL;
  remotify_editor_status = NULL;
  remotify_editor_keyboard = NULL;
  remotify_editor_lock_button = NULL;
  remotify_editor_reserve_button = NULL;
  remotifyEditorLocalMacValid = false;
}

static void remotify_editor_value_focus_cb(lv_event_t *e) {
  (void)e;
  if (!remotify_editor_keyboard || !remotify_editor_value) return;
  const uint16_t fieldId = lv_dropdown_get_selected(remotify_editor_field);
  lv_keyboard_set_mode(
      remotify_editor_keyboard,
      (fieldId == static_cast<uint8_t>(remotify::ModelField::ModelName) ||
       fieldId == static_cast<uint8_t>(remotify::ModelField::StateName))
          ? LV_KEYBOARD_MODE_TEXT_LOWER
          : LV_KEYBOARD_MODE_NUMBER);
  lv_keyboard_set_textarea(remotify_editor_keyboard, remotify_editor_value);
  lv_obj_set_hidden(remotify_editor_keyboard, false);
}

static void remotify_editor_keyboard_cb(lv_event_t *e) {
  const lv_event_code_t code = lv_event_get_code(e);
  if (code == LV_EVENT_READY || code == LV_EVENT_CANCEL) {
    if (remotify_editor_keyboard) {
      lv_obj_set_hidden(remotify_editor_keyboard, true);
    }
  }
}

static bool read_editor_integer(int32_t *value) {
  if (!remotify_editor_value || !value) return false;
  const char *text = lv_textarea_get_text(remotify_editor_value);
  if (!text || text[0] == '\0') return false;
  char *end = NULL;
  const long parsed = strtol(text, &end, 10);
  if (!end || *end != '\0' || parsed < INT32_MIN || parsed > INT32_MAX) {
    return false;
  }
  *value = static_cast<int32_t>(parsed);
  return true;
}

static void remotify_editor_apply_cb(lv_event_t *e) {
  (void)e;
  if (!activeRemotifyModel || !activeRemotifyModelValid ||
      !remotifyControlReady || isRemotifyOperationPending()) {
    if (remotify_editor_status) {
      lv_label_set_text(remotify_editor_status,
                        "Keine freigegebene Verbindung oder Operation aktiv.");
    }
    return;
  }

  const uint16_t selectedChannel =
      lv_dropdown_get_selected(remotify_editor_channel);
  const uint8_t channelId =
      selectedChannel == 0 ? 0 : static_cast<uint8_t>(selectedChannel);
  const uint8_t fieldId =
      static_cast<uint8_t>(lv_dropdown_get_selected(remotify_editor_field));
  if ((channelId == 0 &&
       fieldId != static_cast<uint8_t>(remotify::ModelField::ModelName)) ||
      (channelId != 0 &&
       fieldId == static_cast<uint8_t>(remotify::ModelField::ModelName))) {
    lv_label_set_text(remotify_editor_status,
                      "Modellname nur fuer Modell; andere Felder fuer Kanaele.");
    return;
  }
  if (channelId == 0) {
    if ((activeRemotifyModel->modelLockedFields &
         remotify::LockModelName) != 0U) {
      lv_label_set_text(remotify_editor_status,
                        "Modellname ist im Mapping gesperrt.");
      return;
    }
  } else {
    const remotify::ChannelDefinition &channel =
        activeRemotifyModel->channels[channelId - 1U];
    const uint16_t lockBit = get_remotify_field_lock_bit(fieldId);
    if ((channel.otaLockedFields & lockBit) != 0U) {
      lv_label_set_text(remotify_editor_status,
                        "Dieses Feld ist im Mapping gesperrt.");
      return;
    }
  }

  remotify::ModelPatch patch = {};
  memcpy(patch.modelMac, receiverMAC, sizeof(patch.modelMac));
  patch.baseRevision = activeRemotifyModel->revision;
  patch.channelId = channelId;
  patch.fieldId = fieldId;
  patch.elementIndex = static_cast<uint8_t>(
      lv_dropdown_get_selected(remotify_editor_state));
  const char *text = lv_textarea_get_text(remotify_editor_value);
  if (!text || text[0] == '\0') {
    lv_label_set_text(remotify_editor_status, "Wert darf nicht leer sein.");
    return;
  }

  if (fieldId == static_cast<uint8_t>(remotify::ModelField::ModelName) ||
      fieldId == static_cast<uint8_t>(remotify::ModelField::StateName)) {
    const size_t maxLength =
        fieldId == static_cast<uint8_t>(remotify::ModelField::ModelName)
            ? sizeof(activeRemotifyModel->modelName)
            : sizeof(activeRemotifyModel->channels[0].stateName[0]);
    const size_t textLength = strlen(text);
    if (textLength == 0 || textLength + 1U > maxLength ||
        textLength + 1U > sizeof(patch.value)) {
      lv_label_set_text(remotify_editor_status, "Text ist zu lang.");
      return;
    }
    memcpy(patch.value, text, textLength + 1U);
    patch.valueLength = static_cast<uint8_t>(textLength + 1U);
  } else {
    int32_t value = 0;
    if (!read_editor_integer(&value)) {
      lv_label_set_text(remotify_editor_status,
                        "Bitte einen gueltigen ganzzahligen Wert eingeben.");
      return;
    }
    if (fieldId == static_cast<uint8_t>(remotify::ModelField::Active)) {
      if (value < 0 || value > 1) {
        lv_label_set_text(remotify_editor_status, "Aktiv muss 0 oder 1 sein.");
        return;
      }
      patch.value[0] = static_cast<uint8_t>(value);
      patch.valueLength = 1;
    } else if (fieldId == static_cast<uint8_t>(remotify::ModelField::Role)) {
      if (value < 0 || value > 8) {
        lv_label_set_text(remotify_editor_status, "Rolle muss 0 bis 8 sein.");
        return;
      }
      patch.value[0] = static_cast<uint8_t>(value);
      patch.valueLength = 1;
    } else if (fieldId == static_cast<uint8_t>(remotify::ModelField::Type)) {
      if (value < 0 || value > 2) {
        lv_label_set_text(remotify_editor_status, "Typ muss 0 bis 2 sein.");
        return;
      }
      patch.value[0] = static_cast<uint8_t>(value);
      patch.valueLength = 1;
    } else if (fieldId ==
                   static_cast<uint8_t>(remotify::ModelField::FailsafeMode) ||
               fieldId ==
                   static_cast<uint8_t>(remotify::ModelField::StateCount)) {
      const int32_t maximum =
          fieldId == static_cast<uint8_t>(remotify::ModelField::StateCount)
              ? 20
              : 1;
      const int32_t minimum =
          fieldId == static_cast<uint8_t>(remotify::ModelField::StateCount)
              ? 2
              : 0;
      if (value < minimum || value > maximum) {
        lv_label_set_text(remotify_editor_status,
                          "Wert ausserhalb des erlaubten Bereichs.");
        return;
      }
      if (fieldId ==
              static_cast<uint8_t>(remotify::ModelField::StateCount) &&
          activeRemotifyModel->channels[channelId - 1U].type !=
              remotify::ChannelType::MultiState) {
        lv_label_set_text(remotify_editor_status,
                          "State Count erfordert den Typ MultiState.");
        return;
      }
      patch.value[0] = static_cast<uint8_t>(value);
      patch.valueLength = 1;
    } else {
      const bool signedLimit =
          fieldId == static_cast<uint8_t>(remotify::ModelField::ConstrainMin) ||
          fieldId == static_cast<uint8_t>(remotify::ModelField::ConstrainMax) ||
          fieldId == static_cast<uint8_t>(remotify::ModelField::CenterOffset);
      const uint8_t minField =
          static_cast<uint8_t>(remotify::ModelField::ConstrainMin);
      const uint8_t maxField =
          static_cast<uint8_t>(remotify::ModelField::ConstrainMax);
      if ((fieldId == minField && (value < -500 || value > 0)) ||
          (fieldId == maxField && (value < 0 || value > 500)) ||
          (fieldId ==
               static_cast<uint8_t>(remotify::ModelField::CenterOffset) &&
           (value < -500 || value > 500)) ||
          (!signedLimit && (value < 1000 || value > 2000))) {
        lv_label_set_text(remotify_editor_status,
                          "Wert ausserhalb des erlaubten Bereichs.");
        return;
      }
      remotify::putU16le(patch.value, static_cast<uint16_t>(value));
      patch.valueLength = 2;
    }
  }

  if (!sendRemotifyModelPatch(patch)) {
    lv_label_set_text(remotify_editor_status,
                      "Patch konnte nicht gesendet werden.");
    return;
  }
  lv_label_set_text(remotify_editor_status,
                    "Patch gesendet; bestaetige Ergebnis abwarten.");
  remotifyEditorDisplayedResult = remotify::OperationResult::Busy;
}

static void remotify_editor_access_cb(lv_event_t *e) {
  lv_obj_t *statusLabel =
      remotify_editor_status && lv_obj_is_valid(remotify_editor_status)
          ? remotify_editor_status
          : remotify_access_status;
  const bool reservation =
      reinterpret_cast<intptr_t>(lv_event_get_user_data(e)) != 0;
  if (!activeRemotifyModel || !activeRemotifyModelValid ||
      getRemotifySession() == 0 || isRemotifyOperationPending()) {
    if (statusLabel) {
      lv_label_set_text(statusLabel, "Modellzugriff aktuell nicht verfuegbar.");
    }
    return;
  }
  uint8_t localMac[6] = {0};
  if (!remotifyEditorLocalMacValid &&
      esp_wifi_get_mac(WIFI_IF_STA, localMac) == ESP_OK) {
    memcpy(remotifyEditorLocalMac, localMac, sizeof(localMac));
    remotifyEditorLocalMacValid = true;
  }
  if (!remotifyEditorLocalMacValid) {
    if (statusLabel) {
      lv_label_set_text(statusLabel,
                        "Sender-MAC konnte nicht gelesen werden.");
    }
    return;
  }
  const bool owned = reservation
      ? activeRemotifyModel->reserved &&
            memcmp(activeRemotifyModel->reservedOwnerMac,
                   remotifyEditorLocalMac, 6) == 0
      : activeRemotifyModel->modelDefinitionLocked &&
            memcmp(activeRemotifyModel->ownerMac,
                   remotifyEditorLocalMac, 6) == 0;
  const bool sent = sendRemotifyModelAccess(
      reservation, owned ? remotify::AccessAction::Release
                         : remotify::AccessAction::Acquire);
  if (statusLabel) {
    lv_label_set_text(statusLabel,
                      sent ? "Zugriffsoperation gesendet."
                           : "Zugriffsoperation konnte nicht gesendet werden.");
  }
  if (sent) remotifyEditorDisplayedResult = remotify::OperationResult::Busy;
  if (sent) remotifyAccessDisplayedResult = remotify::OperationResult::Busy;
}

static void remotify_model_access_btn_cb(lv_event_t *e) {
  (void)e;
  if (!activeRemotifyModelValid || remotify_access_popup) return;
  remotify_access_popup = lv_obj_create(lv_screen_active());
  lv_obj_set_size(remotify_access_popup, 300, 115);
  lv_obj_center(remotify_access_popup);
  lv_obj_set_flex_flow(remotify_access_popup, LV_FLEX_FLOW_COLUMN);
  lv_obj_set_style_pad_all(remotify_access_popup, 6, 0);
  lv_obj_t *title = lv_label_create(remotify_access_popup);
  lv_label_set_text(title, "Modellzugriff verwalten");
  remotify_access_status = lv_label_create(remotify_access_popup);
  lv_label_set_text(remotify_access_status,
                    remotifyControlReady
                        ? "Verbindung freigegeben."
                        : "Konfigurations-Failsafe aktiv.");
  remotifyAccessDisplayedResult = getLastRemotifyOperationResult();
  lv_obj_t *buttons = lv_obj_create(remotify_access_popup);
  lv_obj_set_size(buttons, LV_PCT(100), 34);
  lv_obj_set_flex_flow(buttons, LV_FLEX_FLOW_ROW);
  lv_obj_set_flex_align(buttons, LV_FLEX_ALIGN_SPACE_EVENLY,
                        LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
  lv_obj_set_style_pad_all(buttons, 0, 0);
  lv_obj_set_style_border_width(buttons, 0, 0);
  lv_obj_set_style_bg_opa(buttons, LV_OPA_TRANSP, 0);
  lv_obj_t *lock = lv_button_create(buttons);
  lv_obj_set_size(lock, 90, 30);
  lv_obj_add_event_cb(lock, remotify_editor_access_cb, LV_EVENT_CLICKED,
                      NULL);
  lv_label_set_text(lv_label_create(lock), "Sperren / entsperren");
  lv_obj_t *reserve = lv_button_create(buttons);
  lv_obj_set_size(reserve, 90, 30);
  lv_obj_add_event_cb(reserve, remotify_editor_access_cb, LV_EVENT_CLICKED,
                      reinterpret_cast<void *>(1));
  lv_label_set_text(lv_label_create(reserve), "Reservieren / loesen");
  lv_obj_t *close = lv_button_create(buttons);
  lv_obj_set_size(close, 75, 30);
  lv_obj_add_event_cb(close, [](lv_event_t *event) {
    (void)event;
    if (remotify_access_popup && lv_obj_is_valid(remotify_access_popup)) {
      lv_obj_delete(remotify_access_popup);
    }
    remotify_access_popup = NULL;
    remotify_access_status = NULL;
    remotifyEditorLocalMacValid = false;
  }, LV_EVENT_CLICKED, NULL);
  lv_label_set_text(lv_label_create(close), "Schliessen");
}

static void remotify_edit_model_btn_cb(lv_event_t *e) {
  (void)e;
  if (!activeRemotifyModelValid || !remotifyControlReady ||
      isRemotifyOperationPending() || remotify_editor) {
    return;
  }
  remotifyEditorLocalMacValid =
      esp_wifi_get_mac(WIFI_IF_STA, remotifyEditorLocalMac) == ESP_OK;
  remotifyEditorDisplayedResult = getLastRemotifyOperationResult();

  // Create main editor window (larger for better UX)
  remotify_editor = lv_obj_create(lv_screen_active());
  lv_obj_set_size(remotify_editor, 540, 450);
  lv_obj_center(remotify_editor);
  lv_obj_set_flex_flow(remotify_editor, LV_FLEX_FLOW_COLUMN);
  lv_obj_set_style_pad_all(remotify_editor, 6, 0);
  lv_obj_set_style_pad_row(remotify_editor, 4, 0);
  lv_obj_set_style_bg_color(remotify_editor, lv_color_hex(0x171717), 0);
  lv_obj_set_style_border_width(remotify_editor, 2, 0);
  lv_obj_set_style_border_color(remotify_editor,
                                lv_palette_main(LV_PALETTE_BLUE), 0);

  // Title
  lv_obj_t *title = lv_label_create(remotify_editor);
  lv_label_set_text(title, "Modelldefinition");
  lv_obj_set_style_text_color(title, lv_color_white(), 0);

  // Create tabview with 2 tabs: "Modell" and "Kanäle"
  remotify_editor_tabview = lv_tabview_create(remotify_editor);
  lv_obj_set_scrollable(lv_tabview_get_content(remotify_editor_tabview), false);
  lv_obj_set_size(remotify_editor_tabview, LV_PCT(100), LV_PCT(100));
  lv_tabview_set_tab_bar_position(remotify_editor_tabview, LV_DIR_TOP);

  // TAB 1: Modell-Info (Modelname, Failsafe, Access buttons, Summary)
  remotify_editor_tab_model = lv_tabview_add_tab(remotify_editor_tabview, "Info");
  lv_obj_set_flex_flow(remotify_editor_tab_model, LV_FLEX_FLOW_COLUMN);
  lv_obj_set_style_pad_all(remotify_editor_tab_model, 6, 0);
  lv_obj_set_style_pad_row(remotify_editor_tab_model, 4, 0);

  // Summary box
  lv_obj_t *summaryContainer = lv_obj_create(remotify_editor_tab_model);
  lv_obj_set_width(summaryContainer, LV_PCT(100));
  lv_obj_set_height(summaryContainer, 70);
  lv_obj_set_scroll_dir(summaryContainer, LV_DIR_VER);
  lv_obj_set_style_pad_all(summaryContainer, 4, 0);
  lv_obj_set_style_bg_color(summaryContainer, lv_color_hex(0x0a0a0a), 0);
  lv_obj_set_style_border_width(summaryContainer, 1, 0);
  lv_obj_set_style_border_color(summaryContainer, lv_palette_darken(LV_PALETTE_BLUE, 2), 0);
  
  remotify_editor_summary = lv_label_create(summaryContainer);
  lv_obj_set_width(remotify_editor_summary, LV_PCT(100));
  lv_obj_set_style_text_font(remotify_editor_summary, &lv_font_montserrat_10, 0);

  // Access buttons container
  lv_obj_t *access_container = lv_obj_create(remotify_editor_tab_model);
  lv_obj_set_width(access_container, LV_PCT(100));
  lv_obj_set_height(access_container, 40);
  lv_obj_set_flex_flow(access_container, LV_FLEX_FLOW_ROW);
  lv_obj_set_flex_align(access_container, LV_FLEX_ALIGN_SPACE_EVENLY, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
  lv_obj_set_style_pad_all(access_container, 2, 0);
  lv_obj_set_style_border_width(access_container, 0, 0);
  lv_obj_set_style_bg_opa(access_container, LV_OPA_TRANSP, 0);

  remotify_editor_lock_button = lv_button_create(access_container);
  lv_obj_set_size(remotify_editor_lock_button, 140, 32);
  lv_obj_add_event_cb(remotify_editor_lock_button, remotify_editor_access_cb,
                      LV_EVENT_CLICKED, NULL);
  lv_label_set_text(lv_label_create(remotify_editor_lock_button), "Def. sperren");

  remotify_editor_reserve_button = lv_button_create(access_container);
  lv_obj_set_size(remotify_editor_reserve_button, 140, 32);
  lv_obj_add_event_cb(remotify_editor_reserve_button,
                      remotify_editor_access_cb, LV_EVENT_CLICKED,
                      reinterpret_cast<void *>(1));
  lv_label_set_text(lv_label_create(remotify_editor_reserve_button),
                    "Reservieren");

  // TAB 2: Kanal-Editor
  remotify_editor_tab_channels = lv_tabview_add_tab(remotify_editor_tabview, "Kanäle");
  lv_obj_set_flex_flow(remotify_editor_tab_channels, LV_FLEX_FLOW_COLUMN);
  lv_obj_set_style_pad_all(remotify_editor_tab_channels, 6, 0);
  lv_obj_set_style_pad_row(remotify_editor_tab_channels, 4, 0);

  // Channel selector
  lv_obj_t *ch_label = lv_label_create(remotify_editor_tab_channels);
  lv_label_set_text(ch_label, "Kanal:");
  lv_obj_set_style_text_color(ch_label, lv_color_hex(0xcccccc), 0);
  
  remotify_editor_channel = lv_dropdown_create(remotify_editor_tab_channels);
  lv_obj_set_width(remotify_editor_channel, LV_PCT(100));
  char channelOptions[256] = "MODELL";
  for (uint8_t i = 1; i <= remotify::kChannelCount; ++i) {
    char option[12];
    snprintf(option, sizeof(option), "\nCH%02u", static_cast<unsigned>(i));
    strncat(channelOptions, option,
            sizeof(channelOptions) - strlen(channelOptions) - 1U);
  }
  lv_dropdown_set_options(remotify_editor_channel, channelOptions);

  // Field selector
  lv_obj_t *field_label = lv_label_create(remotify_editor_tab_channels);
  lv_label_set_text(field_label, "Feld:");
  lv_obj_set_style_text_color(field_label, lv_color_hex(0xcccccc), 0);
  
  remotify_editor_field = lv_dropdown_create(remotify_editor_tab_channels);
  lv_obj_set_width(remotify_editor_field, LV_PCT(100));
  lv_dropdown_set_options(
      remotify_editor_field,
      "Modelname\nAktiv (0/1)\nRolle (0-8)\nTyp (0-2)\nLimit Min\n"
      "Limit Max\nCenter Offset\nFailsafe Modus (0/1)\n"
      "Failsafe PWM\nState Anzahl (2-20)\nState Name");

  // State selector
  lv_obj_t *state_label = lv_label_create(remotify_editor_tab_channels);
  lv_label_set_text(state_label, "State:");
  lv_obj_set_style_text_color(state_label, lv_color_hex(0xcccccc), 0);
  
  remotify_editor_state = lv_dropdown_create(remotify_editor_tab_channels);
  lv_obj_set_width(remotify_editor_state, LV_PCT(100));
  lv_dropdown_set_options(
      remotify_editor_state,
      "State 1\nState 2\nState 3\nState 4\nState 5\nState 6\nState 7\n"
      "State 8\nState 9\nState 10\nState 11\nState 12\nState 13\n"
      "State 14\nState 15\nState 16\nState 17\nState 18\nState 19\nState 20");

  // Value input
  lv_obj_t *value_label = lv_label_create(remotify_editor_tab_channels);
  lv_label_set_text(value_label, "Wert:");
  lv_obj_set_style_text_color(value_label, lv_color_hex(0xcccccc), 0);
  
  remotify_editor_value = lv_textarea_create(remotify_editor_tab_channels);
  lv_obj_set_width(remotify_editor_value, LV_PCT(100));
  lv_textarea_set_one_line(remotify_editor_value, true);
  lv_textarea_set_max_length(remotify_editor_value, 31);
  lv_textarea_set_placeholder_text(remotify_editor_value, "Wert eingeben");
  lv_obj_add_event_cb(remotify_editor_value, remotify_editor_value_focus_cb,
                      LV_EVENT_FOCUSED, NULL);

  // Status message
  remotify_editor_status = lv_label_create(remotify_editor_tab_channels);
  lv_label_set_text(remotify_editor_status,
                    "NONE-Kanäle hinzufügen; locks=gesperrt");
  lv_obj_set_width(remotify_editor_status, LV_PCT(100));
  lv_obj_set_style_text_color(remotify_editor_status, lv_color_hex(0xffaa00), 0);

  // Bottom action buttons (Apply/Send and Close)
  lv_obj_t *actions = lv_obj_create(remotify_editor);
  lv_obj_set_size(actions, LV_PCT(100), 40);
  lv_obj_set_flex_flow(actions, LV_FLEX_FLOW_ROW);
  lv_obj_set_flex_align(actions, LV_FLEX_ALIGN_SPACE_EVENLY,
                        LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
  lv_obj_set_style_pad_all(actions, 2, 0);
  lv_obj_set_style_border_width(actions, 0, 0);
  lv_obj_set_style_bg_opa(actions, LV_OPA_TRANSP, 0);

  lv_obj_t *apply = lv_button_create(actions);
  lv_obj_set_size(apply, 100, 32);
  lv_obj_add_event_cb(apply, remotify_editor_apply_cb, LV_EVENT_CLICKED, NULL);
  lv_label_set_text(lv_label_create(apply), "Senden");

  lv_obj_t *close = lv_button_create(actions);
  lv_obj_set_size(close, 100, 32);
  lv_obj_add_event_cb(close, remotify_editor_close_cb, LV_EVENT_CLICKED, NULL);
  lv_label_set_text(lv_label_create(close), "Schließen");

  // Keyboard for text input
  remotify_editor_keyboard = lv_keyboard_create(lv_screen_active());
  lv_obj_set_size(remotify_editor_keyboard, LV_PCT(100), 130);
  lv_obj_align(remotify_editor_keyboard, LV_ALIGN_BOTTOM_MID, 0, 0);
  lv_obj_set_hidden(remotify_editor_keyboard, true);
  lv_obj_add_event_cb(remotify_editor_keyboard, remotify_editor_keyboard_cb,
                      LV_EVENT_ALL, NULL);
  update_remotify_editor_summary();
}

/**
 * @brief Zyklische Aktualisierungsfunktion der Modellseite (berechnet und zeigt die exakte Restlaufzeit in Sekunden).
 */
void update_models_page_ui(void) {
  if (lbl_pairing_status && lv_obj_is_valid(lbl_pairing_status) &&
      is_pairing_window_active()) {
    unsigned long elapsed = millis() - pairingWindowStartTime;
    int remainingSec = (int)((PAIRING_WINDOW_DURATION_MS - elapsed) / 1000);
    if (remainingSec < 0) remainingSec = 0;

    char statusBuf[32];
    snprintf(statusBuf, sizeof(statusBuf), "PAIRING (%ds)...", remainingSec);
    lv_label_set_text(lbl_pairing_status, statusBuf);
    lv_obj_set_style_text_color(lbl_pairing_status, lv_palette_main(LV_PALETTE_ORANGE), 0);
  } else if (lbl_pairing_status && lv_obj_is_valid(lbl_pairing_status)) {
    lv_label_set_text(lbl_pairing_status, "Bereit");
    lv_obj_set_style_text_color(lbl_pairing_status, lv_color_white(), 0);
  }

  if (btn_edit_model && lv_obj_is_valid(btn_edit_model)) {
    const bool connected = activeModelIndex >= 0 &&
        activeModelIndex < MAX_PAIRED_MODELS && hasTelemetry &&
        millis() - lastTelemetryTime < 2000U;
    if (connected && activeRemotifyModelValid && remotifyControlReady) {
      lv_obj_clear_state(btn_edit_model, LV_STATE_DISABLED);
    } else {
      lv_obj_add_state(btn_edit_model, LV_STATE_DISABLED);
    }
  }
  if (btn_model_access && lv_obj_is_valid(btn_model_access)) {
    const bool connected = activeModelIndex >= 0 &&
        activeModelIndex < MAX_PAIRED_MODELS && hasTelemetry &&
        millis() - lastTelemetryTime < 2000U && activeRemotifyModelValid;
    if (connected) {
      lv_obj_clear_state(btn_model_access, LV_STATE_DISABLED);
    } else {
      lv_obj_add_state(btn_model_access, LV_STATE_DISABLED);
    }
  }
  if (remotify_access_status && lv_obj_is_valid(remotify_access_status) &&
      !isRemotifyOperationPending()) {
    const remotify::OperationResult result =
        getLastRemotifyOperationResult();
    if (result != remotifyAccessDisplayedResult) {
      remotifyAccessDisplayedResult = result;
      if (result == remotify::OperationResult::Accepted) {
        lv_label_set_text(remotify_access_status,
                          "Zugriffsoperation bestaetigt.");
      } else if (result == remotify::OperationResult::Timeout) {
        lv_label_set_text(remotify_access_status,
                          "Keine Bestaetigung; Status erneut pruefen.");
      } else if (result == remotify::OperationResult::Locked ||
                 result == remotify::OperationResult::Unauthorized ||
                 result == remotify::OperationResult::Busy) {
        lv_label_set_text(remotify_access_status,
                          "Zugriffsoperation abgelehnt.");
      }
    }
  }
  if (remotify_editor && lv_obj_is_valid(remotify_editor)) {
    update_remotify_editor_summary();
    const remotify::OperationResult operationResult =
        getLastRemotifyOperationResult();
    if (remotify_editor_status && lv_obj_is_valid(remotify_editor_status) &&
        !isRemotifyOperationPending() &&
        operationResult != remotifyEditorDisplayedResult) {
      remotifyEditorDisplayedResult = operationResult;
      switch (operationResult) {
        case remotify::OperationResult::Accepted:
          lv_label_set_text(remotify_editor_status, "OTA-Operation bestaetigt.");
          break;
        case remotify::OperationResult::StaleRevision:
          lv_label_set_text(remotify_editor_status,
                            "Modellrevision veraltet; Modell wird neu geladen.");
          break;
        case remotify::OperationResult::Locked:
        case remotify::OperationResult::Unauthorized:
          lv_label_set_text(remotify_editor_status,
                            "Operation durch Sperre oder Berechtigung abgelehnt.");
          break;
        case remotify::OperationResult::Busy:
          lv_label_set_text(remotify_editor_status, "Operation laeuft.");
          break;
        case remotify::OperationResult::Timeout:
          lv_label_set_text(remotify_editor_status,
                            "Keine Bestaetigung; Modellstatus pruefen.");
          break;
        case remotify::OperationResult::SendFailure:
          lv_label_set_text(remotify_editor_status,
                            "Funk-Operation konnte nicht gesendet werden.");
          break;
        case remotify::OperationResult::Invalid:
        case remotify::OperationResult::StorageFailure:
        default:
          break;
      }
    }
  }
}

/**
 * @brief Bereinigt saemtliche UI-Ressourcen der Modellseite beim Verlassen des Tabs.
 */
void cleanup_models_page(void) {
  if (remotify_editor || remotify_editor_keyboard) {
    remotify_editor_close_cb(NULL);
  }
  if (remotify_access_popup && lv_obj_is_valid(remotify_access_popup)) {
    lv_obj_delete(remotify_access_popup);
  }
  remotify_access_popup = NULL;
  remotify_access_status = NULL;
  if (tab_models_container && lv_obj_is_valid(tab_models_container)) {
    lv_obj_clean(tab_models_container);
  }
  tab_models_container = NULL;
  lbl_pairing_status = NULL;
  btn_start_pairing = NULL;
  btn_edit_model = NULL;
  btn_model_access = NULL;
  remotify_editor = NULL;
  remotify_editor_tabview = NULL;
  remotify_editor_tab_model = NULL;
  remotify_editor_tab_channels = NULL;
  remotify_editor_summary = NULL;
  remotify_editor_channel = NULL;
  remotify_editor_field = NULL;
  remotify_editor_state = NULL;
  remotify_editor_value = NULL;
  remotify_editor_status = NULL;
  remotify_editor_keyboard = NULL;
  list_models_cont = NULL;
}
#pragma endregion
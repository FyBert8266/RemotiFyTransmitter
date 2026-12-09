/**
 * @file espnow_comm.cpp
 * @version 1.4.6
 * @brief ESP-NOW Kommunikation, Modelltransfer, sitzungsunabhaengige Verfuegbarkeit,
 *        Top-Bar und Dashboard-Neuaufbau bei Modellwechsel.
 * @Version_info v1.4.6: Verarbeitung von pendingIncomingConfig (handle_received_config_logic) aus
 *               onDataReceive() entkoppelt (process_pending_received_config() im Haupt-Loop via
 *               update_async_model_config_sender()); alle bestehenden Zeilen und Debug-BlÃ¶cke erhalten.
 *               v1.4.5: Linker-Fehler ('undefined reference to last_active_idx' und 'build_dashboard_page()')
 *               durch entkoppelten weak-Hook (on_active_model_changed_ui_hook) via lv_async_call behoben.
 *               v1.4.4: Top-Bar verwendet bevorzugt pairedModels[modelIdx].config.modelName (mit Fallback auf
 *               pairedModels[modelIdx].modelName); bei Modellwechsel (multi_model_btn_cb) wird bei aktivem
 *               Dashboard-Tab (last_active_idx == 0) asynchron build_dashboard_page() ausgeloesst.
 */


#include <Arduino.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_now.h>
#include <lvgl.h>
#include <esp_heap_caps.h>
#include "config_types.h"
#include "espnow_comm.h"
#include "SerialInterface.h"
#include "audio_module.h"
#include "pairing_manager.h"
#include "model_page.h"
#include "models_page.h"
#include "RemotiFyProtocol.h"
#include "RemotiFyModel.h"
#include "RemotiFyStorage.h"
#include "core_tasks.h"

// Externe Deklaration der Verarbeitungsfunktion fuer empfangene Konfigurationen (model_page.cpp)
extern void handle_received_config_logic(void);

/**
 * @brief Optionaler UI-Hook bei Aenderung des aktiven Modells (kann in Haupt-Sketch oder Dashboard ueberschrieben werden).
 * @param newModelIndex Neuer aktiver Modell-Index (-1 = kein Modell aktiv).
 */
__attribute__((weak)) void on_active_model_changed_ui_hook(int newModelIndex) {
  (void)newModelIndex;
}

#pragma region GLOBALS_AND_STATICS
/** @brief Dynamisch alloziertes Array der gepairten Modelle (PSRAM bevorzugt, Fallback interner Heap). */
PairedModelInfo *pairedModels = NULL;

/**
 * @brief Alloziert das pairedModels-Array dynamisch, falls noch nicht geschehen.
 * @return true bei Erfolg, sonst false.
 */
bool ensure_paired_models_allocated(void) {
  if (pairedModels != NULL) return true;

  size_t totalBytes = sizeof(PairedModelInfo) * MAX_PAIRED_MODELS;
  pairedModels = (PairedModelInfo *)heap_caps_malloc(totalBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (pairedModels == NULL) {
    pairedModels = (PairedModelInfo *)heap_caps_malloc(totalBytes, MALLOC_CAP_8BIT);
  }
  if (pairedModels != NULL) {
    memset(pairedModels, 0, totalBytes);
  if (SerialInterface::isModuleEnabled(SerialInterface::Module::Memory)) {
    SerialInterface::printDebug(SerialInterface::Module::Memory, "[MEM] pairedModels dynamisch alloziert: %u Bytes (%d Slots)\n",
                  (unsigned int)totalBytes, MAX_PAIRED_MODELS);
  }
    return true;
  }

  if (SerialInterface::isModuleEnabled(SerialInterface::Module::EspNow)) {
  SerialInterface::printDebug(SerialInterface::Module::EspNow, "[ERROR] Konnte pairedModels (%u Bytes) nicht allozieren!\n",
                (unsigned int)totalBytes);
  }
  return false;
}

/** @brief Aktuelle Anzahl der erfolgreich gepairten Modelle im System. */
int8_t pairedModelCount = 0;

/** @brief Index des aktuell aktiven und verbundenen Modells im pairedModels-Array (-1 = kein Modell aktiv). */
int8_t activeModelIndex = -1;

/** @brief Kompatibilitaets-Bruecke: MAC-Adresse des aktiven Modells fuer Core-Tasks. */
uint8_t receiverMAC[6] = {0};

/** @brief Zwischenspeicher fuer die zuletzt empfangenen Telemetriedaten des aktiven Modells. */
TelemetryMessage incomingTelemetry;

/** @brief Flag: Gibt an, ob gueltige Telemetriedaten fuer das aktive Modell vorliegen. */
bool hasTelemetry = false;

/** @brief Zeitstempel (Millis) des letzten erfolgreichen Telemetrie-Empfangs vom aktiven Modell. */
unsigned long lastTelemetryTime = 0;

remotify::ModelDefinition *activeRemotifyModel = nullptr;
bool activeRemotifyModelValid = false;
bool remotifyControlReady = false;
remotify::Telemetry incomingRemotifyTelemetry = {};

#define pendingRemotifyModel (*activeRemotifyModel)
static bool pendingRemotifyModelValid = false;
static bool pendingRemotifyNeedsProcessing = false;
static bool pendingRemotifyAcceptSent = false;
static bool pendingRemotifyModelCompatible = false;
static bool pendingRemotifyModelIsInitial = false;
static uint8_t pendingRemotifyModelMac[6] = {0};
static uint32_t remotifySession = 0;
static uint8_t localStationMac[6] = {};
static bool localStationMacValid = false;
static portMUX_TYPE availabilityMux = portMUX_INITIALIZER_UNLOCKED;
static uint32_t remotifyControlSequence = 0;
static unsigned long remotifyModelRequestMs = 0;
static uint8_t remotifyModelRequestRetries = 0;
static unsigned long remotifyAcceptanceMs = 0;
static uint8_t remotifyAcceptanceRetries = 0;
static uint8_t *remotifyModelAssembly = nullptr;
static uint64_t remotifyModelAssemblyMask = 0;
static uint16_t remotifyModelAssemblyChunks = 0;
static uint32_t remotifyModelAssemblyLength = 0;
static uint32_t remotifyModelAssemblyCrc = 0;
static uint32_t remotifyModelAssemblyTransaction = 0;
static uint8_t remotifyModelAssemblyMac[6] = {0};
static unsigned long remotifyModelAssemblyLastMs = 0;
static uint8_t remotifyOperationFrame[250] = {0};
static size_t remotifyOperationFrameSize = 0;
static uint32_t remotifyOperationTransaction = 0;
static unsigned long remotifyOperationSentMs = 0;
static uint8_t remotifyOperationRetries = 0;
static uint8_t remotifyOperationRequestType = 0;
static bool remotifyOperationPending = false;
static bool remotifyOperationStatusReady = false;
static remotify::OperationStatus remotifyOperationStatus = {};
static uint32_t remotifyOperationStatusTransaction = 0;
static portMUX_TYPE remotifyOperationMux = portMUX_INITIALIZER_UNLOCKED;
static remotify::OperationResult lastRemotifyOperationResult =
    remotify::OperationResult::Invalid;
static uint32_t nextRemotifyOperationId = 1U;
struct RemotifyChannelOutputConfig {
  int16_t constrainMin;
  int16_t constrainMax;
  int16_t centerOffset;
};
static RemotifyChannelOutputConfig remotifyOutputConfig[remotify::kChannelCount] = {};
static portMUX_TYPE remotifyOutputConfigMux = portMUX_INITIALIZER_UNLOCKED;

static void syncRemotifyOutputConfig(void) {
  if (!activeRemotifyModel) return;
  portENTER_CRITICAL(&remotifyOutputConfigMux);
  for (uint8_t i = 0; i < remotify::kChannelCount; ++i) {
    const remotify::ChannelDefinition &channel =
        activeRemotifyModel->channels[i];
    remotifyOutputConfig[i] = {channel.constrainMin, channel.constrainMax,
                               channel.centerOffset};
  }
  portEXIT_CRITICAL(&remotifyOutputConfigMux);
}

bool getRemotifyChannelOutputConfig(uint8_t channelIndex,
                                    int16_t *constrainMin,
                                    int16_t *constrainMax,
                                    int16_t *centerOffset) {
  if (channelIndex >= remotify::kChannelCount || !constrainMin ||
      !constrainMax || !centerOffset || !activeRemotifyModelValid) {
    return false;
  }
  portENTER_CRITICAL(&remotifyOutputConfigMux);
  const RemotifyChannelOutputConfig config =
      remotifyOutputConfig[channelIndex];
  portEXIT_CRITICAL(&remotifyOutputConfigMux);
  *constrainMin = config.constrainMin;
  *constrainMax = config.constrainMax;
  *centerOffset = config.centerOffset;
  return true;
}

static void reset_remotify_model_assembly(void) {
  remotifyModelAssemblyMask = 0;
  remotifyModelAssemblyChunks = 0;
  remotifyModelAssemblyLength = 0;
  remotifyModelAssemblyCrc = 0;
  remotifyModelAssemblyTransaction = 0;
  memset(remotifyModelAssemblyMac, 0, sizeof(remotifyModelAssemblyMac));
  remotifyModelAssemblyLastMs = 0;
}

uint32_t getRemotifyModelRevision(void) {
  return activeRemotifyModelValid && activeRemotifyModel
             ? activeRemotifyModel->revision
             : 0U;
}

uint32_t getRemotifySession(void) {
  return remotifySession;
}

uint32_t getRemotifyActiveMask(void) {
  if (!activeRemotifyModelValid || !activeRemotifyModel) return 0;
  uint32_t activeMask = 0;
  for (uint8_t i = 0; i < 16U; ++i) {
    if (activeRemotifyModel->channels[i].active) activeMask |= (1UL << i);
  }
  return activeMask;
}

bool requestRemotifyModelFromPeer(const uint8_t *peerMac) {
  if (!peerMac || !ensure_paired_models_allocated()) return false;
  if (remotifyModelAssembly == nullptr) {
    remotifyModelAssembly = static_cast<uint8_t *>(
        heap_caps_malloc(remotify::kMaximumModelSize, MALLOC_CAP_8BIT));
    if (remotifyModelAssembly == nullptr) {
      SerialInterface::printError(
          "[REMOTIFY] Kein Speicher fuer Modelluebertragung verfuegbar.");
      return false;
    }
  }
  bool paired = false;
  for (int i = 0; i < MAX_PAIRED_MODELS; ++i) {
    if (pairedModels[i].isPaired &&
        memcmp(pairedModels[i].macAddress, peerMac, 6) == 0) {
      paired = true;
      break;
    }
  }
  if (!paired) return false;
  remotifySession = esp_random();
  if (remotifySession == 0) remotifySession = millis() | 1U;
  activeRemotifyModelValid = false;
  remotifyControlReady = false;
  pendingRemotifyModelValid = false;
  pendingRemotifyNeedsProcessing = false;
  pendingRemotifyAcceptSent = false;
  remotifyModelRequestMs = millis();
  remotifyModelRequestRetries = 0;
  remotifyAcceptanceMs = 0;
  remotifyAcceptanceRetries = 0;
  reset_remotify_model_assembly();

  uint8_t frame[remotify::kFrameHeaderSize + remotify::kFrameCrcSize];
  size_t frameSize = 0;
  if (!remotify::encodeHeader(
          frame, sizeof(frame), &frameSize,
          static_cast<uint8_t>(remotify::MessageType::ModelGet), 0,
          remotifySession, ++remotifyControlSequence, 0, nullptr)) {
    return false;
  }
  return esp_now_send(peerMac, frame, frameSize) == ESP_OK;
}

/** @brief Array von Zeigern auf die LVGL-Schaltflaechen der Top-Bar. */
lv_obj_t *model_btn_array[MAX_VISIBLE_TOP_BAR];

// Globale / statische Puffer fuer den Empfang von Konfigurations-Chunks (MSG_TYPE_CONFIG_DATA)
ModelConfig pendingIncomingConfig;
static ModelConfig incomingConfigBuffer;
static uint8_t expectedSenderChunks = 0;
static uint32_t receivedSenderChunksMask = 0;
static uint16_t activeSenderTransferId = 0;
static uint8_t senderTransferSourceMAC[6] = {0};
static bool senderConfigTransferActive = false;
static unsigned long lastSenderChunkMs = 0;
static const unsigned long senderChunkTimeoutMs = 1000;
static volatile bool pendingConfigReadyToProcess = false;

// Globale Variablen fuer den asynchronen Config-Versand
static bool isSendingConfigAsync = false;
static int asyncBytesSent = 0;
static uint8_t asyncChunkIdx = 0;
static uint8_t asyncTotalChunks = 0;
static uint16_t asyncTransferId = 0;
static unsigned long lastAsyncChunkTime = 0;
static ModelConfig asyncConfigCopy;
static uint8_t asyncTargetMac[6];
static uint16_t nextConfigTransferId = 0;

static portMUX_TYPE txDiagnosticsMux = portMUX_INITIALIZER_UNLOCKED;
static uint32_t txCallbackSuccessCount = 0;
static uint32_t txCallbackFailureCount = 0;
static uint32_t txQueueErrorCount = 0;

static void onDataSent(const uint8_t *macAddr, esp_now_send_status_t status) {
  (void)macAddr;
  portENTER_CRITICAL(&txDiagnosticsMux);
  if (status == ESP_NOW_SEND_SUCCESS) {
    txCallbackSuccessCount++;
  } else {
    txCallbackFailureCount++;
  }
  portEXIT_CRITICAL(&txDiagnosticsMux);
}

/**
 * @brief Liefert den aktuell gueltigen Anzeigenamen eines gepairten Modells fuer Top-Bar und UI.
 * @param modelIdx Index im pairedModels-Array.
 * @return Zeiger auf den Modellnamen.
 */
static const char *get_display_model_name(int modelIdx) {
  if (pairedModels != NULL && modelIdx >= 0 && modelIdx < MAX_PAIRED_MODELS) {
    if (strlen(pairedModels[modelIdx].config.modelName) > 0) {
      return pairedModels[modelIdx].config.modelName;
    }
    if (strlen(pairedModels[modelIdx].modelName) > 0) {
      return pairedModels[modelIdx].modelName;
    }
  }
  return "Unbekannt";
}

/**
 * @brief Asynchroner LVGL-Callback zum Benachrichtigen der UI bei Modellwechsel.
 * @param user_data Aktiver Modell-Index als intptr_t.
 */
static void notify_model_switch_async_cb(void *user_data) {
  int newIdx = (int)(intptr_t)user_data;
  if (newIdx != activeModelIndex) return;
  if (SerialInterface::isModuleEnabled(SerialInterface::Module::EspNow)) {
  SerialInterface::printDebug(SerialInterface::Module::EspNow, "[DEBUG] Modellwechsel UI-Hook ausgeloesst (newModelIndex=%d).\n", newIdx);
  }
  on_active_model_changed_ui_hook(newIdx);
}

/**
 * @brief Verarbeitet eine komplett empfangene Konfiguration sicher ausserhalb von onDataReceive().
 */
void process_pending_received_config(void) {
  if (!pendingConfigReadyToProcess) return;
  pendingConfigReadyToProcess = false;
  handle_received_config_logic();
}

static const char *getRemotifyRoleName(remotify::ChannelRole role) {
  switch (role) {
    case remotify::ChannelRole::STEERING: return "STEERING";
    case remotify::ChannelRole::THROTTLE: return "THROTTLE";
    case remotify::ChannelRole::GEARBOX: return "GEARBOX";
    case remotify::ChannelRole::LIGHT: return "LIGHT";
    case remotify::ChannelRole::INDICATOR: return "INDICATOR";
    case remotify::ChannelRole::HORN: return "HORN";
    case remotify::ChannelRole::WINCH: return "WINCH";
    case remotify::ChannelRole::MISC: return "MISC";
    case remotify::ChannelRole::NONE:
    default: return "NONE";
  }
}

static bool initializeRemotifySenderProfile(int modelIndex) {
  if (!pairedModels || modelIndex < 0 || modelIndex >= MAX_PAIRED_MODELS ||
      pairedModels[modelIndex].config.channelCount != 0 ||
      !activeRemotifyModel) return false;

  ModelConfig profile = {};
  strncpy(profile.modelName, activeRemotifyModel->modelName,
          sizeof(profile.modelName) - 1U);
  profile.channelCount = MAX_CHANNELS;
  for (uint8_t i = 0; i < MAX_CHANNELS; ++i) {
    const remotify::ChannelDefinition &modelChannel =
        activeRemotifyModel->channels[i];
    ChannelConfig &channel = profile.channels[i];
    if (modelChannel.role == remotify::ChannelRole::NONE) {
      snprintf(channel.name, sizeof(channel.name), "CH%02u",
               static_cast<unsigned>(i + 1U));
    } else {
      strncpy(channel.name, getRemotifyRoleName(modelChannel.role),
              sizeof(channel.name) - 1U);
    }
    channel.hardwareInputChannel = 0;
    channel.type = static_cast<uint8_t>(modelChannel.type);
    channel.behaviour = BEHAVIOUR_RESTORE_ZERO;
    channel.curveType = CURVE_LINEAR;
    channel.failsafeType = FAILSAFE_VALUE;
    channel.failsafeValue = modelChannel.failsafeValue;
    channel.constrainMin = 0;
    channel.constrainMax = 0;
    channel.trim = 0;
    channel.dampingForward = 0;
    channel.dampingReturn = 0;
    channel.deadband = 0;
    channel.increment = 20;
    if (modelChannel.type == remotify::ChannelType::MultiState) {
      size_t used = 0;
      for (uint8_t state = 0; state < modelChannel.stateCount; ++state) {
        const int written = snprintf(
            channel.states + used, sizeof(channel.states) - used,
            "%s%s", state == 0 ? "" : ",",
            modelChannel.stateName[state]);
        if (written < 0 ||
            static_cast<size_t>(written) >= sizeof(channel.states) - used) {
          channel.states[0] = '\0';
          break;
        }
        used += static_cast<size_t>(written);
      }
    }
  }
  pairedModels[modelIndex].config = profile;
  save_paired_models_to_fs();
  return true;
}

static bool isRemotifyProfileCompatibleWithModel(void) {
  if (!pairedModels || activeModelIndex < 0 ||
      activeModelIndex >= MAX_PAIRED_MODELS || !activeRemotifyModelValid) {
    return false;
  }
  const ModelConfig &profile = pairedModels[activeModelIndex].config;
  if (profile.channelCount > MAX_CHANNELS) return false;
  for (uint8_t i = 0; i < 16U; ++i) {
    const remotify::ChannelDefinition &channel =
        activeRemotifyModel->channels[i];
    if (!channel.active) continue;
    if (i >= profile.channelCount ||
        profile.channels[i].type != static_cast<uint8_t>(channel.type)) {
      return false;
    }
  }
  return true;
}

bool acceptPendingRemotifyModel(bool profileSaved) {
  if (!pendingRemotifyModelValid ||
      !remotify::validateModelDefinition(pendingRemotifyModel)) {
    return false;
  }
  if (!pendingRemotifyModelCompatible &&
      !(profileSaved && isRemotifyProfileCompatibleWithModel())) {
    return false;
  }
  pendingRemotifyModelCompatible = true;
  activeRemotifyModelValid = true;
  syncRemotifyOutputConfig();
  const bool createdProfile =
      initializeRemotifySenderProfile(activeModelIndex);
  if (createdProfile && pairedModels && activeModelIndex >= 0 &&
      activeModelIndex < MAX_PAIRED_MODELS) {
    portENTER_CRITICAL(&configMux);
    currentConfig = pairedModels[activeModelIndex].config;
    portEXIT_CRITICAL(&configMux);
    lastSavedConfig = pairedModels[activeModelIndex].config;
    is_config_changed = false;
  }
  remotifyControlReady = false;

  remotify::ControlAcceptance acceptance = {};
  memcpy(acceptance.modelMac, pendingRemotifyModel.modelMac, 6);
  acceptance.modelRevision = pendingRemotifyModel.revision;
  acceptance.modelFingerprint = pendingRemotifyModel.fingerprint;
  uint8_t frame[remotify::kFrameHeaderSize + 14 +
                remotify::kFrameCrcSize];
  size_t frameSize = 0;
  if (!remotify::encodeControlAcceptance(
          frame, sizeof(frame), &frameSize, remotifySession,
          ++remotifyControlSequence, acceptance)) {
    return false;
  }
  if (esp_now_send(pendingRemotifyModelMac, frame, frameSize) != ESP_OK) {
    SerialInterface::printError(
        "[REMOTIFY] CONTROL_ACCEPT konnte nicht gesendet werden.");
    return false;
  }
  pendingRemotifyAcceptSent = true;
  remotifyAcceptanceMs = millis();
  return true;
}

bool isRemotifyOperationPending(void) {
  return remotifyOperationPending;
}

remotify::OperationResult getLastRemotifyOperationResult(void) {
  return lastRemotifyOperationResult;
}

static bool beginRemotifyOperation(uint8_t requestType,
                                   const uint8_t *frame, size_t frameSize) {
  const bool accessOperation =
      requestType == static_cast<uint8_t>(remotify::MessageType::ModelLock) ||
      requestType == static_cast<uint8_t>(remotify::MessageType::ModelReserve);
  if (!activeRemotifyModelValid ||
      (!remotifyControlReady && !accessOperation) || !frame ||
      frameSize == 0 || frameSize > sizeof(remotifyOperationFrame)) {
    return false;
  }
  remotify::FrameHeader frameHeader = {};
  if (!remotify::decodeHeader(frame, frameSize, &frameHeader, nullptr) ||
      frameHeader.session != remotifySession ||
      frameHeader.type != requestType) {
    return false;
  }
  portENTER_CRITICAL(&remotifyOperationMux);
  if (remotifyOperationPending) {
    portEXIT_CRITICAL(&remotifyOperationMux);
    return false;
  }
  memcpy(remotifyOperationFrame, frame, frameSize);
  remotifyOperationFrameSize = frameSize;
  remotifyOperationRequestType = requestType;
  remotifyOperationTransaction = frameHeader.transaction;
  remotifyControlSequence = frameHeader.sequence;
  nextRemotifyOperationId = frameHeader.transaction;
  remotifyOperationPending = true;
  remotifyOperationStatusReady = false;
  remotifyOperationRetries = 0;
  remotifyOperationSentMs = millis();
  lastRemotifyOperationResult = remotify::OperationResult::Busy;
  portEXIT_CRITICAL(&remotifyOperationMux);
  const esp_err_t result = esp_now_send(receiverMAC, remotifyOperationFrame,
                                        remotifyOperationFrameSize);
  if (result != ESP_OK) {
    portENTER_CRITICAL(&remotifyOperationMux);
    remotifyOperationPending = false;
    portEXIT_CRITICAL(&remotifyOperationMux);
    lastRemotifyOperationResult = remotify::OperationResult::SendFailure;
    return false;
  }
  return true;
}

bool sendRemotifyModelPatch(const remotify::ModelPatch &patch) {
  if (!activeRemotifyModel || !activeRemotifyModelValid ||
      !remotifyControlReady ||
      memcmp(patch.modelMac, receiverMAC, 6) != 0 ||
      patch.baseRevision != activeRemotifyModel->revision) {
    return false;
  }
  uint8_t frame[remotify::kFrameHeaderSize + 14U + 32U +
                remotify::kFrameCrcSize];
  size_t frameSize = 0;
  uint32_t sequence = remotifyControlSequence + 1U;
  uint32_t transaction = nextRemotifyOperationId + 1U;
  if (sequence == 0) sequence = 1U;
  if (transaction == 0) transaction = 1U;
  if (!remotify::encodeModelPatch(
          frame, sizeof(frame), &frameSize, remotifySession, sequence,
          transaction, patch)) {
    return false;
  }
  return beginRemotifyOperation(
      static_cast<uint8_t>(remotify::MessageType::ModelPatch), frame,
      frameSize);
}

bool sendRemotifyModelAccess(bool reservation,
                             remotify::AccessAction action) {
  if (!activeRemotifyModel || !activeRemotifyModelValid ||
      remotifySession == 0) return false;
  remotify::AccessRequest request = {};
  memcpy(request.modelMac, receiverMAC, sizeof(request.modelMac));
  request.action = static_cast<uint8_t>(action);
  const uint8_t type = static_cast<uint8_t>(
      reservation ? remotify::MessageType::ModelReserve
                  : remotify::MessageType::ModelLock);
  uint8_t frame[remotify::kFrameHeaderSize + 7U +
                remotify::kFrameCrcSize];
  size_t frameSize = 0;
  uint32_t sequence = remotifyControlSequence + 1U;
  uint32_t transaction = nextRemotifyOperationId + 1U;
  if (sequence == 0) sequence = 1U;
  if (transaction == 0) transaction = 1U;
  if (!remotify::encodeAccessRequest(
          frame, sizeof(frame), &frameSize, type, remotifySession,
          sequence, transaction, request)) {
    return false;
  }
  return beginRemotifyOperation(type, frame, frameSize);
}

static bool applyRemotifyPatchLocally(const remotify::ModelPatch &patch,
                                      bool *structuralChange) {
  if (!activeRemotifyModel || !structuralChange) return false;
  remotify::ModelDefinition &model = *activeRemotifyModel;
  *structuralChange = false;
  if (patch.channelId > remotify::kChannelCount ||
      patch.valueLength == 0 || patch.valueLength > sizeof(patch.value)) {
    return false;
  }
  remotify::ChannelDefinition *channel =
      patch.channelId == 0 ? nullptr
                           : &model.channels[patch.channelId - 1U];
  if (patch.channelId == 0 &&
      patch.fieldId != static_cast<uint8_t>(remotify::ModelField::ModelName)) {
    return false;
  }
  const uint32_t previousRevision = model.revision;
  const uint32_t previousFingerprint = model.fingerprint;
  remotify::ChannelDefinition previousChannel = {};
  if (channel) previousChannel = *channel;
  char previousModelName[sizeof(model.modelName)];
  memcpy(previousModelName, model.modelName, sizeof(previousModelName));
  bool valid = false;

  const auto recomputeStatePwm = [](remotify::ChannelDefinition &definition) {
    for (uint8_t state = 0; state < definition.stateCount; ++state) {
      const uint32_t numerator = (2U * state + 1U) * 1000U;
      definition.statePwm[state] = static_cast<uint16_t>(
          1000U + (numerator + definition.stateCount) /
                      (2U * definition.stateCount));
    }
  };

  if (!channel) {
    if (patch.valueLength >= 2U &&
        patch.valueLength <= sizeof(model.modelName) &&
        patch.value[patch.valueLength - 1U] == '\0' &&
        memchr(patch.value, '\0', patch.valueLength) ==
            patch.value + patch.valueLength - 1U) {
      memcpy(model.modelName, patch.value, patch.valueLength);
      memset(model.modelName + patch.valueLength, 0,
             sizeof(model.modelName) - patch.valueLength);
      valid = true;
    }
  } else {
    const uint8_t *value = patch.value;
    switch (static_cast<remotify::ModelField>(patch.fieldId)) {
      case remotify::ModelField::Active:
        if (patch.valueLength == 1U && value[0] <= 1U) {
          channel->active = value[0];
          valid = true;
        }
        break;
      case remotify::ModelField::Role:
        if (patch.valueLength == 1U &&
            value[0] <= static_cast<uint8_t>(remotify::ChannelRole::MISC)) {
          channel->role = static_cast<remotify::ChannelRole>(value[0]);
          valid = true;
        }
        break;
      case remotify::ModelField::Type:
        if (patch.valueLength == 1U &&
            value[0] <= static_cast<uint8_t>(remotify::ChannelType::MultiState)) {
          channel->type = static_cast<remotify::ChannelType>(value[0]);
          if (channel->type != remotify::ChannelType::MultiState) {
            channel->stateCount = 0;
          } else if (channel->stateCount < 2U) {
            channel->stateCount = 2U;
            strncpy(channel->stateName[0],
                    channel->role == remotify::ChannelRole::GEARBOX
                        ? "N" : "0",
                    sizeof(channel->stateName[0]) - 1U);
            strncpy(channel->stateName[1], "1",
                    sizeof(channel->stateName[1]) - 1U);
          }
          if (channel->type == remotify::ChannelType::MultiState) {
            recomputeStatePwm(*channel);
          }
          valid = true;
        }
        break;
      case remotify::ModelField::ConstrainMin:
      case remotify::ModelField::ConstrainMax:
      case remotify::ModelField::CenterOffset:
      case remotify::ModelField::FailsafeValue:
        if (patch.valueLength == 2U) {
          const int16_t signedValue =
              static_cast<int16_t>(remotify::getU16le(value));
          if (patch.fieldId ==
              static_cast<uint8_t>(remotify::ModelField::ConstrainMin)) {
            channel->constrainMin = signedValue;
          } else if (patch.fieldId ==
                     static_cast<uint8_t>(remotify::ModelField::ConstrainMax)) {
            channel->constrainMax = signedValue;
          } else if (patch.fieldId ==
                     static_cast<uint8_t>(remotify::ModelField::CenterOffset)) {
            channel->centerOffset = signedValue;
          } else {
            channel->failsafeValue = remotify::getU16le(value);
          }
          valid = true;
        }
        break;
      case remotify::ModelField::FailsafeMode:
        if (patch.valueLength == 1U &&
            value[0] <= static_cast<uint8_t>(remotify::FailsafeMode::Value)) {
          channel->failsafeMode =
              static_cast<remotify::FailsafeMode>(value[0]);
          valid = true;
        }
        break;
      case remotify::ModelField::StateCount:
        if (patch.valueLength == 1U && value[0] <= 20U) {
          channel->stateCount = value[0];
          recomputeStatePwm(*channel);
          valid = true;
        }
        break;
      case remotify::ModelField::StateName:
        if (patch.elementIndex < channel->stateCount &&
            patch.valueLength > 1U &&
            patch.valueLength <= sizeof(channel->stateName[0]) &&
            value[patch.valueLength - 1U] == '\0' &&
            memchr(value, '\0', patch.valueLength) ==
                value + patch.valueLength - 1U) {
          memcpy(channel->stateName[patch.elementIndex], value,
                 patch.valueLength);
          memset(channel->stateName[patch.elementIndex] + patch.valueLength,
                 0, sizeof(channel->stateName[patch.elementIndex]) -
                        patch.valueLength);
          valid = true;
        }
        break;
      case remotify::ModelField::ModelName:
      default:
        break;
    }
  }

  if (!valid || !remotify::validateModelDefinition(model)) {
    if (channel) *channel = previousChannel;
    memcpy(model.modelName, previousModelName, sizeof(model.modelName));
    model.revision = previousRevision;
    model.fingerprint = previousFingerprint;
    return false;
  }
  if (channel &&
      (channel->active != previousChannel.active ||
       channel->type != previousChannel.type)) {
    *structuralChange = true;
  }
  return true;
}

static void processRemotifyOperationResult(void) {
  remotify::OperationStatus status = {};
  uint32_t statusTransaction = 0;
  uint32_t expectedTransaction = 0;
  bool haveStatus = false;
  bool timedOut = false;
  uint8_t requestType = 0;
  uint8_t savedFrame[250] = {0};
  size_t savedFrameSize = 0;
  uint8_t operationFrame[250] = {0};
  size_t operationFrameSize = 0;

  portENTER_CRITICAL(&remotifyOperationMux);
  if (remotifyOperationPending && remotifyOperationStatusReady) {
    status = remotifyOperationStatus;
    statusTransaction = remotifyOperationStatusTransaction;
    haveStatus = true;
    requestType = remotifyOperationRequestType;
    expectedTransaction = remotifyOperationTransaction;
    operationFrameSize = remotifyOperationFrameSize;
    memcpy(operationFrame, remotifyOperationFrame, operationFrameSize);
    remotifyOperationStatusReady = false;
    remotifyOperationPending = false;
  } else if (remotifyOperationPending &&
             millis() - remotifyOperationSentMs >=
                 remotify::kAckTimeoutMs) {
    if (remotifyOperationRetries < remotify::kRetryCount) {
      ++remotifyOperationRetries;
      remotifyOperationSentMs = millis();
      savedFrameSize = remotifyOperationFrameSize;
      memcpy(savedFrame, remotifyOperationFrame, savedFrameSize);
    } else {
      remotifyOperationPending = false;
      lastRemotifyOperationResult = remotify::OperationResult::Timeout;
      timedOut = true;
    }
  }
  portEXIT_CRITICAL(&remotifyOperationMux);

  if (timedOut) {
    SerialInterface::printError(
        "[REMOTIFY] OTA-Operation ohne Anwendungs-ACK; Verbindung bleibt im bisherigen Zustand.");
  }
  if (savedFrameSize > 0) {
    const esp_err_t sendResult =
        esp_now_send(receiverMAC, savedFrame, savedFrameSize);
    if (sendResult != ESP_OK) {
      SerialInterface::printError(
          "[REMOTIFY] Wiederholung einer OTA-Operation konnte nicht gesendet werden.");
    }
  }
  if (!haveStatus || statusTransaction != expectedTransaction) return;
  lastRemotifyOperationResult = status.result;
  if (status.result != remotify::OperationResult::Accepted) {
    SerialInterface::printError(
        "[REMOTIFY] OTA-Operation abgelehnt (Code %u, Revision %lu).",
        static_cast<unsigned>(status.result),
        static_cast<unsigned long>(status.revision));
    if (status.result == remotify::OperationResult::StaleRevision) {
      requestRemotifyModelFromPeer(receiverMAC);
    }
    return;
  }

  if (!activeRemotifyModel || !activeRemotifyModelValid) return;
  bool structuralChange = false;
  if (requestType ==
      static_cast<uint8_t>(remotify::MessageType::ModelPatch)) {
    remotify::ModelPatch patch = {};
    if (!remotify::decodeModelPatch(
            operationFrame, operationFrameSize, &patch,
            nullptr, nullptr, nullptr) ||
        !applyRemotifyPatchLocally(patch, &structuralChange)) {
      remotifyControlReady = false;
      requestRemotifyModelFromPeer(receiverMAC);
      return;
    }
  } else if (requestType ==
             static_cast<uint8_t>(remotify::MessageType::ModelLock)) {
    activeRemotifyModel->modelDefinitionLocked =
        memcmp(status.ownerMac, "\0\0\0\0\0\0", 6) != 0;
    memcpy(activeRemotifyModel->ownerMac, status.ownerMac, 6);
  } else if (requestType ==
             static_cast<uint8_t>(remotify::MessageType::ModelReserve)) {
    activeRemotifyModel->reserved =
        memcmp(status.ownerMac, "\0\0\0\0\0\0", 6) != 0;
    memcpy(activeRemotifyModel->reservedOwnerMac, status.ownerMac, 6);
  }

  activeRemotifyModel->revision = status.revision;
  activeRemotifyModel->fingerprint = status.fingerprint;
  if (!remotify::validateModelDefinition(*activeRemotifyModel) ||
      remotify::calculateModelFingerprint(*activeRemotifyModel) !=
          status.fingerprint) {
    remotifyControlReady = false;
    requestRemotifyModelFromPeer(receiverMAC);
    return;
  }
  if (structuralChange) {
    remotifyControlReady = false;
    pendingRemotifyModelValid = true;
    pendingRemotifyModelCompatible = false;
    pendingRemotifyModelIsInitial = false;
    pendingRemotifyNeedsProcessing = false;
    pendingRemotifyAcceptSent = false;
    memcpy(pendingRemotifyModelMac, receiverMAC, 6);
    remotify::ModelDefinition *previous =
        static_cast<remotify::ModelDefinition *>(
            malloc(sizeof(remotify::ModelDefinition)));
    if (previous &&
        remotify::loadStoredModelDefinition(activeRemotifyModel->modelMac,
                                            previous)) {
      show_remotify_model_change_popup(*activeRemotifyModel, previous, false,
                                       false);
    } else {
      show_remotify_model_change_popup(*activeRemotifyModel, nullptr, false,
                                       false);
    }
    free(previous);
  } else if (!remotify::saveStoredModelDefinition(*activeRemotifyModel)) {
    remotifyControlReady = false;
    requestRemotifyModelFromPeer(receiverMAC);
    return;
  }
  syncRemotifyOutputConfig();
  refresh_models_list_ui();
}

void process_pending_remotify_model(void) {
  processRemotifyOperationResult();
  const unsigned long now = millis();
  if (pendingRemotifyModelValid && pendingRemotifyAcceptSent &&
      !remotifyControlReady && now - remotifyAcceptanceMs >= 500U &&
      remotifyAcceptanceRetries < remotify::kRetryCount) {
    ++remotifyAcceptanceRetries;
    pendingRemotifyAcceptSent = false;
    acceptPendingRemotifyModel();
  }
  if (!pendingRemotifyModelValid && activeModelIndex >= 0 &&
      remotifySession != 0 && !remotifyControlReady &&
      now - remotifyModelRequestMs >= 3000U &&
      remotifyModelRequestRetries < remotify::kRetryCount) {
    const uint8_t retryNumber = remotifyModelRequestRetries + 1U;
    requestRemotifyModelFromPeer(receiverMAC);
    remotifyModelRequestRetries = retryNumber;
  }
  if (!pendingRemotifyModelValid || !pendingRemotifyNeedsProcessing) return;
  pendingRemotifyNeedsProcessing = false;
  remotify::ModelDefinition *accepted =
      static_cast<remotify::ModelDefinition *>(
          heap_caps_malloc(sizeof(remotify::ModelDefinition),
                           MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  if (accepted == nullptr) {
    accepted = static_cast<remotify::ModelDefinition *>(
        heap_caps_malloc(sizeof(remotify::ModelDefinition), MALLOC_CAP_8BIT));
  }
  if (accepted == nullptr) {
    SerialInterface::printError(
        "[REMOTIFY] Kein Speicher fuer Konfigurationsvergleich verfuegbar.");
    pendingRemotifyNeedsProcessing = true;
    return;
  }
  if (!remotify::validateModelDefinition(pendingRemotifyModel)) {
    heap_caps_free(accepted);
    pendingRemotifyModelValid = false;
    activeRemotifyModelValid = false;
    SerialInterface::printError(
        "[REMOTIFY] Empfangenes Modell ist ungueltig; Steuerung bleibt gesperrt.");
    return;
  }
  activeRemotifyModelValid = true;
  syncRemotifyOutputConfig();
  const bool hasAccepted = remotify::loadStoredModelDefinition(
      pendingRemotifyModel.modelMac, accepted);
  pendingRemotifyModelIsInitial = !hasAccepted;
  pendingRemotifyModelCompatible =
      !hasAccepted ||
      remotify::isModelChangeCompatible(*accepted, pendingRemotifyModel);

  if (hasAccepted &&
      accepted->fingerprint == pendingRemotifyModel.fingerprint) {
    activeRemotifyModelValid = true;
    pendingRemotifyModelCompatible = true;
    if (!pendingRemotifyAcceptSent) acceptPendingRemotifyModel();
    heap_caps_free(accepted);
    return;
  }

  show_remotify_model_change_popup(
      pendingRemotifyModel,
      hasAccepted ? accepted : nullptr,
      pendingRemotifyModelCompatible,
      pendingRemotifyModelIsInitial);
  heap_caps_free(accepted);
}

#pragma endregion

#pragma region INTERNAL_VRAM_DIAGNOSE
/**
 * @brief Gibt den aktuellen LVGL-VRAM-Status im seriellen Monitor aus (zur Speicherdiagnose).
 * @param tag Bezeichner fuer den Aufrufkontext.
 */
static void print_vram_status_comm(const char *tag) {
  if (SerialInterface::isModuleEnabled(SerialInterface::Module::Memory)) {
  lv_mem_monitor_t mon;
  lv_mem_monitor(&mon);
  SerialInterface::printDebug(SerialInterface::Module::Memory, "[VRAM DIAGNOSE] [%s] Auslastung: %d%% | Groesster freier Block: %u Bytes\n",
                tag, (int)mon.used_pct, (unsigned int)mon.free_biggest_size);
  }
}
#pragma endregion

#pragma region ESP_NOW_CALLBACKS
/**
 * @brief Zentraler Callback beim Empfang von ESP-NOW Daten mit strukturiertem switch-case Dispatcher und Debug-Ausgaben.
 * @param macAddr MAC-Adresse des Senders.
 * @param incomingData Zeiger auf die empfangenen Rohdaten.
 * @param len Laenge der Daten in Bytes.
 */
static void onDataReceive(const uint8_t *macAddr, const uint8_t *incomingData, int len) {
  if (len < 1 || !macAddr || !incomingData) {
  if (SerialInterface::isModuleEnabled(SerialInterface::Module::EspNow)) {
    SerialInterface::printDebug(SerialInterface::Module::EspNow, "[ESP-NOW DEBUG] onDataReceive abgebrochen: len=%d, macAddr oder Daten ungueltig.", len);
  }
    return;
  }
  if (!ensure_paired_models_allocated()) return;

  remotify::FrameHeader frameHeader = {};
  const uint8_t *framePayload = nullptr;
  if (!remotify::decodeHeader(incomingData, static_cast<size_t>(len),
                              &frameHeader, &framePayload)) {
    return;
  }

  if (frameHeader.type ==
      static_cast<uint8_t>(remotify::MessageType::Hello)) {
    remotify::PairingControl pairing = {};
    if (remotify::decodePairingControl(
            incomingData, static_cast<size_t>(len), frameHeader.type,
            &pairing, nullptr) &&
        pairing.action ==
            static_cast<uint8_t>(remotify::PairingAction::Discover) &&
        memcmp(pairing.targetMac, macAddr, sizeof(pairing.targetMac)) == 0) {
      handle_discovered_peer_during_pairing(
          macAddr, pairing.modelName, pairing.nonce);
    }
    return;
  }

  if (frameHeader.type == static_cast<uint8_t>(remotify::MessageType::Ack)) {
    remotify::PairingControl pairing = {};
    if (remotify::decodePairingControl(
            incomingData, static_cast<size_t>(len), frameHeader.type,
            &pairing, nullptr) &&
        pairing.action ==
            static_cast<uint8_t>(remotify::PairingAction::Accepted) &&
        memcmp(pairing.targetMac, macAddr, sizeof(pairing.targetMac)) == 0) {
      handle_pairing_ack(macAddr, pairing.nonce);
    }
    return;
  }

  int senderIndex = -1;
  for (int i = 0; i < MAX_PAIRED_MODELS; ++i) {
    if (pairedModels[i].isPaired &&
        memcmp(pairedModels[i].macAddress, macAddr, 6) == 0) {
      senderIndex = i;
      break;
    }
  }
  if (senderIndex < 0) {
    return;
  }

  if (frameHeader.type ==
      static_cast<uint8_t>(remotify::MessageType::Availability)) {
    if (frameHeader.session != 0 || frameHeader.transaction != 0 ||
        frameHeader.payloadLength != remotify::kAvailabilityPayloadSize ||
        !framePayload || memcmp(framePayload, macAddr, 6) != 0 ||
        (framePayload[6] & ~(remotify::kAvailabilityOccupied |
                             remotify::kAvailabilityReserved)) != 0) {
      return;
    }
    const bool occupiedByOther =
        (framePayload[6] & remotify::kAvailabilityOccupied) &&
        (!localStationMacValid ||
         memcmp(framePayload + 7, localStationMac, 6) != 0);
    const bool reservedByOther =
        (framePayload[6] & remotify::kAvailabilityReserved) &&
        (!localStationMacValid ||
         memcmp(framePayload + 13, localStationMac, 6) != 0);
    portENTER_CRITICAL(&availabilityMux);
    pairedModels[senderIndex].isOccupiedByOther =
        occupiedByOther || reservedByOther;
    pairedModels[senderIndex].lastAvailabilityTime = millis();
    pairedModels[senderIndex].hasAvailability = true;
    portEXIT_CRITICAL(&availabilityMux);
    return;
  }

  if (frameHeader.type ==
          static_cast<uint8_t>(remotify::MessageType::ModelPatchStatus) ||
      frameHeader.type ==
          static_cast<uint8_t>(remotify::MessageType::ModelLockStatus) ||
      frameHeader.type ==
          static_cast<uint8_t>(remotify::MessageType::ModelReserveStatus)) {
    remotify::OperationStatus status = {};
    uint32_t session = 0;
    uint32_t sequence = 0;
    uint32_t transaction = 0;
    if (!remotify::decodeOperationStatus(
            incomingData, static_cast<size_t>(len), frameHeader.type,
            &status, &session, &sequence, &transaction) ||
        session != remotifySession ||
        memcmp(status.modelMac, receiverMAC, 6) != 0 ||
        memcmp(macAddr, receiverMAC, 6) != 0) {
      return;
    }
    (void)sequence;
    portENTER_CRITICAL(&remotifyOperationMux);
    if (remotifyOperationPending &&
        transaction == remotifyOperationTransaction &&
        status.requestType == remotifyOperationRequestType) {
      remotifyOperationStatus = status;
      remotifyOperationStatusTransaction = transaction;
      remotifyOperationStatusReady = true;
    }
    portEXIT_CRITICAL(&remotifyOperationMux);
    return;
  }

  if (frameHeader.type ==
      static_cast<uint8_t>(remotify::MessageType::ModelChunk)) {
    remotify::ModelChunk chunk = {};
    uint32_t session = 0;
    uint32_t transaction = 0;
    if (!remotify::decodeModelChunk(incomingData, static_cast<size_t>(len),
                                    &chunk, &session, &transaction) ||
        session != remotifySession ||
        pendingRemotifyModelValid ||
        (activeModelIndex >= 0 && activeModelIndex != senderIndex)) {
      return;
    }
    if (remotifyModelAssemblyLastMs != 0 &&
        millis() - remotifyModelAssemblyLastMs > 3000U) {
      reset_remotify_model_assembly();
    }
    if (remotifyModelAssemblyMask == 0) {
      remotifyModelAssemblyChunks = chunk.totalChunks;
      remotifyModelAssemblyLength = chunk.totalLength;
      remotifyModelAssemblyCrc = chunk.totalCrc;
      remotifyModelAssemblyTransaction = transaction;
      memcpy(remotifyModelAssemblyMac, macAddr, 6);
    }
    if (chunk.totalChunks != remotifyModelAssemblyChunks ||
        chunk.totalLength != remotifyModelAssemblyLength ||
        chunk.totalCrc != remotifyModelAssemblyCrc ||
        transaction != remotifyModelAssemblyTransaction ||
        memcmp(remotifyModelAssemblyMac, macAddr, 6) != 0) {
      reset_remotify_model_assembly();
      return;
    }
    const uint64_t bit = 1ULL << chunk.index;
    const size_t offset =
        static_cast<size_t>(chunk.index) * remotify::kChunkPayloadSize;
    if (remotifyModelAssemblyMask & bit) {
      if (memcmp(remotifyModelAssembly + offset, chunk.data,
                 chunk.dataLength) != 0) {
        reset_remotify_model_assembly();
      }
      return;
    }
    memcpy(    remotifyModelAssembly + offset, chunk.data, chunk.dataLength);
    remotifyModelAssemblyMask |= bit;
    remotifyModelAssemblyLastMs = millis();
    const uint64_t expectedMask =
        (1ULL << remotifyModelAssemblyChunks) - 1ULL;
    if (remotifyModelAssemblyMask == expectedMask) {
      if (remotify::crc32(remotifyModelAssembly,
                          remotifyModelAssemblyLength) !=
              remotifyModelAssemblyCrc ||
          !remotify::decodeModelDefinition(
              remotifyModelAssembly, remotifyModelAssemblyLength,
              &pendingRemotifyModel) ||
          memcmp(pendingRemotifyModel.modelMac, macAddr, 6) != 0) {
        reset_remotify_model_assembly();
        return;
      }
      memcpy(pendingRemotifyModelMac, macAddr, 6);
      pendingRemotifyModelValid = true;
      pendingRemotifyNeedsProcessing = true;
      pendingRemotifyAcceptSent = false;
      reset_remotify_model_assembly();
      heap_caps_free(remotifyModelAssembly);
      remotifyModelAssembly = nullptr;
    }
    return;
  }

  if (frameHeader.type ==
      static_cast<uint8_t>(remotify::MessageType::ControlReady)) {
    remotify::ControlReady ready = {};
    if (!remotify::decodeControlReady(incomingData, static_cast<size_t>(len),
                                      &ready) ||
        frameHeader.session != remotifySession) {
      return;
    }
    const bool matches = pendingRemotifyModelValid &&
        memcmp(ready.modelMac, pendingRemotifyModel.modelMac, 6) == 0 &&
        ready.modelRevision == pendingRemotifyModel.revision &&
        ready.modelFingerprint == pendingRemotifyModel.fingerprint;
    if (matches && ready.accepted) {
      if (!remotify::saveStoredModelDefinition(pendingRemotifyModel)) {
        activeRemotifyModelValid = false;
        remotifyControlReady = false;
        pendingRemotifyAcceptSent = false;
        SerialInterface::printError(
            "[REMOTIFY] Bestaetigte Modellreferenz konnte nicht gespeichert werden; Steuerung bleibt gesperrt.");
        return;
      }
      activeRemotifyModelValid = true;
      remotifyControlReady = true;
      pendingRemotifyModelValid = false;
      pendingRemotifyAcceptSent = false;
      remotifyAcceptanceRetries = 0;
      pairedModels[senderIndex].lastTelemetryTime = millis();
    } else {
      remotifyControlReady = false;
      pendingRemotifyAcceptSent = false;
      SerialInterface::printError(
          "[REMOTIFY] CONTROL_READY abgelehnt oder stimmt nicht mit Modellrevision/Fingerprint ueberein.");
    }
    return;
  }

  if (frameHeader.type ==
      static_cast<uint8_t>(remotify::MessageType::Telemetry)) {
    remotify::Telemetry telemetry = {};
    uint32_t session = 0;
    if (!remotify::decodeTelemetry(incomingData, static_cast<size_t>(len),
                                   &telemetry, &session) ||
        session != remotifySession ||
        memcmp(telemetry.modelMac, macAddr, 6) != 0) {
      return;
    }
    incomingRemotifyTelemetry = telemetry;
    TelemetryMessage translated = {};
    translated.packetType = MSG_TYPE_TELEMETRY;
    translated.currentGear = 0;
    if (activeRemotifyModelValid) {
      for (const remotify::ChannelDefinition &channel :
           activeRemotifyModel->channels) {
        if (!channel.active ||
            channel.role != remotify::ChannelRole::GEARBOX ||
            channel.type != remotify::ChannelType::MultiState) {
          continue;
        }
        uint8_t nearestState = 0;
        uint16_t nearestDistance = UINT16_MAX;
        for (uint8_t state = 0; state < channel.stateCount; ++state) {
          const uint16_t statePwm = channel.statePwm[state];
          const uint16_t distance =
              statePwm > telemetry.actualGearPwm
                  ? statePwm - telemetry.actualGearPwm
                  : telemetry.actualGearPwm - statePwm;
          if (distance < nearestDistance) {
            nearestDistance = distance;
            nearestState = state;
          }
        }
        translated.currentGear = nearestState;
        break;
      }
    }
    translated.failsafeActive = (telemetry.statusFlags & 0x0001U) != 0;
    translated.configMismatch = !remotifyControlReady;
    translated.liveDataReceived =
        (telemetry.statusFlags & 0x0010U) != 0;
    translated.configReceived = remotifyControlReady;
    translated.rssi = static_cast<int8_t>(telemetry.rssi);
    pairedModels[senderIndex].telemetry = translated;
    pairedModels[senderIndex].hasTelemetry = true;
    pairedModels[senderIndex].lastTelemetryTime = millis();
    if (activeModelIndex == senderIndex) {
      incomingTelemetry = translated;
      hasTelemetry = true;
      lastTelemetryTime = millis();
    }
    return;
  }

  // Framed-only mode: legacy raw structs are not accepted as RemotiFy messages.
  return;

#if 0
  if (SerialInterface::isModuleEnabled(SerialInterface::Module::EspNow)) {
  SerialInterface::printDebug(SerialInterface::Module::EspNow, "[ESP-NOW DEBUG] Paket empfangen! Absender-MAC: %02X:%02X:%02X:%02X:%02X:%02X | Typ: 0x%02X | Laenge: %d",
                               macAddr[0], macAddr[1], macAddr[2],
                               macAddr[3], macAddr[4], macAddr[5],
                               incomingData[0], len);
  }

  int senderIndex = -1;
  for (int i = 0; i < MAX_PAIRED_MODELS; i++) {
    if (pairedModels[i].isPaired && memcmp(pairedModels[i].macAddress, macAddr, 6) == 0) {
      senderIndex = i;
      break;
    }
  }

  if (SerialInterface::isModuleEnabled(SerialInterface::Module::EspNow)) {
  SerialInterface::printDebug(SerialInterface::Module::EspNow, "[ESP-NOW DEBUG] RX Paket: Typ=0x%02X, Laenge=%d, Absender-MAC=%02X:%02X:%02X:%02X:%02X:%02X (Index: %d)",
                               packetType, len,
                               macAddr[0], macAddr[1], macAddr[2],
                               macAddr[3], macAddr[4], macAddr[5],
                               senderIndex);
  }

  switch (packetType) {
    case MSG_TYPE_PAIRING: {
  if (SerialInterface::isModuleEnabled(SerialInterface::Module::EspNow)) {
      SerialInterface::printDebug(SerialInterface::Module::EspNow, "[ESP-NOW DEBUG] Verzweigung: MSG_TYPE_PAIRING (0x03)");
  }
      if (len != (int)sizeof(PairingMessage)) break;
      PairingMessage pMsg;
      memcpy(&pMsg, incomingData, sizeof(pMsg));
      if (pMsg.protocolVersion != PAIRING_PROTOCOL_VERSION) break;
      pMsg.modelName[MAX_NAME_LEN - 1] = '\0';

      if (pMsg.action == PAIRING_ACTION_ACK) {
        if (senderIndex >= 0 && memcmp(pMsg.receiverMAC, macAddr, 6) == 0) {
          handle_pairing_ack(macAddr, pMsg.nonce);
        }
        break;
      }

      if (pMsg.action != PAIRING_ACTION_DISCOVER ||
          !is_pairing_window_active() ||
          senderIndex >= 0 ||
          pMsg.nonce == 0 ||
          memcmp(pMsg.receiverMAC, macAddr, 6) != 0) {
  if (SerialInterface::isModuleEnabled(SerialInterface::Module::EspNow)) {
        SerialInterface::printDebug(SerialInterface::Module::EspNow, "[ESP-NOW DEBUG] Pairing ignoriert (Fenster aktiv: %s, Absender bekannt Index: %d)",
                                     is_pairing_window_active() ? "JA" : "NEIN", senderIndex);
  }
        break;
      }
      if (SerialInterface::isModuleEnabled(SerialInterface::Module::EspNow)) {
        SerialInterface::printDebug(SerialInterface::Module::EspNow, "[ESP-NOW DEBUG] Pairing-Paket gueltig. Name: '%s'", pMsg.modelName);
      }
      handle_discovered_peer_during_pairing(macAddr, pMsg.modelName, pMsg.nonce);
      break;
    }

    case MSG_TYPE_RECEIVER_STATUS: {
  if (SerialInterface::isModuleEnabled(SerialInterface::Module::EspNow)) {
      SerialInterface::printDebug(SerialInterface::Module::EspNow, "[ESP-NOW DEBUG] Verzweigung: MSG_TYPE_RECEIVER_STATUS (0x04)");
  }
      if (len == (int)sizeof(ReceiverStatusMessage)) {
        ReceiverStatusMessage *statusMsg = (ReceiverStatusMessage *)incomingData;
        if (senderIndex >= 0 && senderIndex < MAX_PAIRED_MODELS && pairedModels[senderIndex].isPaired) {
          pairedModels[senderIndex].isOccupiedByOther = statusMsg->isOccupied;
          strncpy(pairedModels[senderIndex].occupantTransmitterName, statusMsg->activeTransmitterName, TRANSMITTER_NAME_LEN - 1);
          pairedModels[senderIndex].occupantTransmitterName[TRANSMITTER_NAME_LEN - 1] = '\0';

          unsigned long oldTime = pairedModels[senderIndex].lastTelemetryTime;
          pairedModels[senderIndex].lastTelemetryTime = millis();

  if (SerialInterface::isModuleEnabled(SerialInterface::Module::EspNow)) {
          SerialInterface::printDebug(SerialInterface::Module::EspNow, "[ESP-NOW DEBUG] Status aktualisiert fuer Modell '%s' (Index %d): Occupied=%s, lastTime: %lu -> %lu",
                                       get_display_model_name(senderIndex), senderIndex,
                                       statusMsg->isOccupied ? "JA" : "NEIN",
                                       oldTime, pairedModels[senderIndex].lastTelemetryTime);
  }
        } else {
  if (SerialInterface::isModuleEnabled(SerialInterface::Module::EspNow)) {
          SerialInterface::printDebug(SerialInterface::Module::EspNow, "[ESP-NOW DEBUG] Status empfangen, aber Absender-Index ungueltig (%d)", senderIndex);
  }
        }
      } else {
  if (SerialInterface::isModuleEnabled(SerialInterface::Module::EspNow)) {
        SerialInterface::printError("[ESP-NOW DEBUG] Fehler: Laenge von ReceiverStatusMessage stimmt nicht! Erwartet: %u, Erhalten: %d",
                                    (unsigned int)sizeof(ReceiverStatusMessage), len);
  }
      }
      break;
    }

    case MSG_TYPE_TELEMETRY: {
  if (SerialInterface::isModuleEnabled(SerialInterface::Module::Telemetry)) {
      SerialInterface::printDebug(SerialInterface::Module::Telemetry, "[TELEMETRY] Paket empfangen.");
  }
      if (len == (int)sizeof(TelemetryMessage)) {
        TelemetryMessage tempTel;
        memcpy(&tempTel, incomingData, sizeof(TelemetryMessage));


        if (senderIndex >= 0) {
          pairedModels[senderIndex].telemetry = tempTel;
          pairedModels[senderIndex].hasTelemetry = true;
          pairedModels[senderIndex].lastTelemetryTime = millis();

  if (SerialInterface::isModuleEnabled(SerialInterface::Module::Telemetry)) {
          SerialInterface::printDebug(SerialInterface::Module::Telemetry, "[TELEMETRY] Modell '%s' (Index %d), RSSI: %d dBm",
                                       get_display_model_name(senderIndex), senderIndex, tempTel.rssi);
  }

          if (activeModelIndex == senderIndex) {
            incomingTelemetry = tempTel;
            hasTelemetry = true;
            lastTelemetryTime = millis();
  if (SerialInterface::isModuleEnabled(SerialInterface::Module::Telemetry)) {
            SerialInterface::printDebug(SerialInterface::Module::Telemetry, "[TELEMETRY] Daten an aktives Modell uebergeben.");
  }
          }
        } else {
  if (SerialInterface::isModuleEnabled(SerialInterface::Module::Telemetry)) {
          SerialInterface::printDebug(SerialInterface::Module::Telemetry, "[TELEMETRY] Daten von unbekanntem Peer empfangen.");
  }
        }
      } else {
  if (SerialInterface::isModuleEnabled(SerialInterface::Module::Telemetry)) {
        SerialInterface::printError("[TELEMETRY][ERROR] Paketlaenge falsch (erwartet %u, erhalten %d)",
                                    (unsigned int)sizeof(TelemetryMessage), len);
  }
      }
      break;
    }

    case MSG_TYPE_CONFIG_DATA: {
      if (senderIndex < 0 || len != (int)sizeof(ESPNowTransferMessage)) break;
      ESPNowTransferMessage msg;
      memcpy(&msg, incomingData, sizeof(msg));

      const uint8_t expectedChunks = (uint8_t)((sizeof(ModelConfig) + 239U) / 240U);
      if (msg.totalChunks != expectedChunks || msg.chunkIndex >= expectedChunks) break;
      const size_t offset = (size_t)msg.chunkIndex * 240U;
      const size_t expectedLength = min((size_t)240U, sizeof(ModelConfig) - offset);
      if (msg.dataLength != expectedLength) break;

      const unsigned long now = millis();
      if (senderConfigTransferActive && now - lastSenderChunkMs > senderChunkTimeoutMs) {
        senderConfigTransferActive = false;
        receivedSenderChunksMask = 0;
      }

      if (!senderConfigTransferActive ||
          msg.transferId != activeSenderTransferId ||
          memcmp(senderTransferSourceMAC, macAddr, 6) != 0) {
        if (msg.chunkIndex != 0) break;
        memset(&incomingConfigBuffer, 0, sizeof(incomingConfigBuffer));
        activeSenderTransferId = msg.transferId;
        memcpy(senderTransferSourceMAC, macAddr, 6);
        expectedSenderChunks = expectedChunks;
        receivedSenderChunksMask = 0;
        senderConfigTransferActive = true;
      }

      const uint32_t chunkBit = 1UL << msg.chunkIndex;
      if ((receivedSenderChunksMask & chunkBit) != 0) break;
      memcpy(((uint8_t *)&incomingConfigBuffer) + offset, msg.payload, expectedLength);
      receivedSenderChunksMask |= chunkBit;
      lastSenderChunkMs = now;
      const uint32_t expectedMask = (1UL << expectedSenderChunks) - 1UL;

      if (receivedSenderChunksMask == expectedMask) {
        pendingIncomingConfig = incomingConfigBuffer;
        senderConfigTransferActive = false;
        receivedSenderChunksMask = 0;
        expectedSenderChunks = 0;

        if (pendingIncomingConfig.channelCount == 0 ||
            pendingIncomingConfig.channelCount > MAX_CHANNELS ||
            memchr(pendingIncomingConfig.modelName, '\0', MAX_NAME_LEN) == NULL) {
          break;
        }

        pairedModels[senderIndex].lastTelemetryTime = now;
        if (pendingIncomingConfig.modelName[0] != '\0') {
          strncpy(pairedModels[senderIndex].modelName, pendingIncomingConfig.modelName, MAX_NAME_LEN - 1);
          pairedModels[senderIndex].modelName[MAX_NAME_LEN - 1] = '\0';
        }

        if (SerialInterface::isModuleEnabled(SerialInterface::Module::EspNow)) {
          SerialInterface::printDebug(SerialInterface::Module::EspNow,
                                      "[ESP-NOW] Modellkonfiguration '%s' (%u Kanaele) vollstaendig empfangen.",
                                      pendingIncomingConfig.modelName,
                                      (unsigned int)pendingIncomingConfig.channelCount);
        }
        pendingConfigReadyToProcess = true;
      }
      break;
    }

    case MSG_TYPE_CONFIG_REQ: {
  if (SerialInterface::isModuleEnabled(SerialInterface::Module::EspNow)) {
      SerialInterface::printDebug(SerialInterface::Module::EspNow, "[ESP-NOW DEBUG] Verzweigung: CONFIG_REQ (0x%02X)", packetType);
  }
      if (senderIndex >= 0 && len == (int)sizeof(ESPNowTransferMessage)) {
        ESPNowTransferMessage request;
        memcpy(&request, incomingData, sizeof(request));
        if (request.chunkIndex != 0 || request.totalChunks != 0 ||
            request.dataLength != 0 || request.transferId != 0) break;
        pairedModels[senderIndex].lastTelemetryTime = millis();
  if (SerialInterface::isModuleEnabled(SerialInterface::Module::EspNow)) {
        SerialInterface::printDebug(SerialInterface::Module::EspNow, "[ESP-NOW DEBUG] lastTelemetryTime aktualisiert durch Config-Paket fuer Index %d", senderIndex);
  }
      }
      break;
    }

    default: {
  if (SerialInterface::isModuleEnabled(SerialInterface::Module::EspNow)) {
      SerialInterface::printDebug(SerialInterface::Module::EspNow, "[ESP-NOW DEBUG] Verzweigung: DEFAULT (Unbekannter Typ 0x%02X)", packetType);
  }
      if (packetType != 0x00 && senderIndex >= 0) {
        pairedModels[senderIndex].lastTelemetryTime = millis();
  if (SerialInterface::isModuleEnabled(SerialInterface::Module::EspNow)) {
        SerialInterface::printDebug(SerialInterface::Module::EspNow, "[ESP-NOW DEBUG] lastTelemetryTime aktualisiert durch Default-Paket fuer Index %d", senderIndex);
  }
      }
      break;
    }
  }
#endif
}
#pragma endregion

#pragma region INITIALIZATION_AND_CONFIG_REQUEST
/**
 * @brief Initialisiert das ESP-NOW Kommunikationsmodul und registriert den Empfangs-Callback.
 */
void init_espnow_comm(void) {
  if (activeRemotifyModel == nullptr) {
    activeRemotifyModel = static_cast<remotify::ModelDefinition *>(
        heap_caps_malloc(sizeof(remotify::ModelDefinition),
                         MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (activeRemotifyModel == nullptr) {
      activeRemotifyModel = static_cast<remotify::ModelDefinition *>(
          heap_caps_malloc(sizeof(remotify::ModelDefinition), MALLOC_CAP_8BIT));
    }
    if (activeRemotifyModel == nullptr) {
      SerialInterface::printError(
          "[REMOTIFY] Kein Speicher fuer Modelldefinition verfuegbar.");
      return;
    }
    memset(activeRemotifyModel, 0, sizeof(*activeRemotifyModel));
  }

  WiFi.mode(WIFI_STA);
  esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
  localStationMacValid = esp_wifi_get_mac(WIFI_IF_STA, localStationMac) == ESP_OK;
  if (!localStationMacValid) {
    SerialInterface::printError("[ESP-NOW] Eigene MAC-Adresse nicht verfuegbar; belegte Modelle gelten als BUSY.");
  }

  if (esp_now_init() != ESP_OK) {
    if (SerialInterface::isModuleEnabled(SerialInterface::Module::EspNow)) {
      SerialInterface::printError("[ESP-NOW] Fehler bei der Initialisierung von ESP-NOW!");
    }
    return;
  }

  ensure_paired_models_allocated();
  // Pairing-Manager initialisieren und gespeicherte Modelle aus LittleFS laden
  init_pairing_manager();

  esp_now_register_recv_cb(onDataReceive);
  esp_now_register_send_cb(onDataSent);
  if (SerialInterface::isModuleEnabled(SerialInterface::Module::EspNow)) {
    SerialInterface::printDebug(SerialInterface::Module::EspNow, "[ESP-NOW] Kommunikationsmodul erfolgreich initialisiert.");
  }
}

void record_live_control_send_result(esp_err_t result) {
  if (result == ESP_OK) return;
  portENTER_CRITICAL(&txDiagnosticsMux);
  txQueueErrorCount++;
  portEXIT_CRITICAL(&txDiagnosticsMux);
}

void update_espnow_diagnostics(void) {
  static unsigned long reportWindowStartMs = 0;
  const unsigned long now = millis();
  if (reportWindowStartMs == 0) {
    reportWindowStartMs = now;
    return;
  }
  if (now - reportWindowStartMs < 10000UL) return;
  reportWindowStartMs = now;

  uint32_t successes;
  uint32_t failures;
  uint32_t queueErrors;
  portENTER_CRITICAL(&txDiagnosticsMux);
  successes = txCallbackSuccessCount;
  failures = txCallbackFailureCount;
  queueErrors = txQueueErrorCount;
  txCallbackSuccessCount = 0;
  txCallbackFailureCount = 0;
  txQueueErrorCount = 0;
  portEXIT_CRITICAL(&txDiagnosticsMux);

  if (!SerialInterface::isModuleEnabled(SerialInterface::Module::EspNow)) return;
  const uint32_t completed = successes + failures;
  const float successPercent = (completed > 0)
                                 ? (100.0f * (float)successes / (float)completed)
                                 : 0.0f;
  SerialInterface::printDebug(SerialInterface::Module::EspNow,
                              "[ESP-NOW TX 10s] MAC-Rueckmeldung: %lu OK, %lu Fehler (%.1f%% OK), Queue-Fehler: %lu",
                              (unsigned long)successes, (unsigned long)failures,
                              successPercent, (unsigned long)queueErrors);
}

/**
 * @brief Sendet eine Anfrage an einen Peer, um dessen aktuelle Modellkonfiguration abzurufen.
 * @param peer_mac 6-Byte MAC-Adresse des Ziel-Empfaengers.
 */
void request_model_config_from_peer(const uint8_t *peer_mac) {
  if (!peer_mac) return;

  ESPNowTransferMessage reqMsg;
  memset(&reqMsg, 0, sizeof(reqMsg));
  reqMsg.packetType = MSG_TYPE_CONFIG_REQ;

  esp_err_t result = esp_now_send(peer_mac, (uint8_t *)&reqMsg, sizeof(reqMsg));
  if (SerialInterface::isModuleEnabled(SerialInterface::Module::EspNow)) {
  if (result == ESP_OK) {
    SerialInterface::printDebug(SerialInterface::Module::EspNow, "[ESP-NOW] Konfigurationsanfrage erfolgreich an Peer gesendet.");
  } else {
    SerialInterface::printError("[ESP-NOW] Fehler beim Senden der Konfigurationsanfrage: %d", result);
  }
  }
}

/**
 * @brief Sendet eine komplette Modellkonfiguration in Chunks per ESP-NOW an einen spezifischen Peer.
 * @param config Referenz auf die zu sendende ModelConfig.
 * @param peer_mac 6-Byte MAC-Adresse des Empfaengers.
 */
void sendModelConfig(const ModelConfig &config, const uint8_t *peer_mac) {
  if (!peer_mac) return;
  if (peer_mac[0] == 0 && peer_mac[1] == 0 && peer_mac[2] == 0 &&
      peer_mac[3] == 0 && peer_mac[4] == 0 && peer_mac[5] == 0) {
  if (SerialInterface::isModuleEnabled(SerialInterface::Module::EspNow)) {
    SerialInterface::printDebug(SerialInterface::Module::EspNow, "[ESP-NOW ERROR] Abbruch: Keine Ziel-MAC (receiverMAC) zugewiesen! Bitte Modell in Top-Bar waehlen.");
  }
    return;
  }

  const uint8_t *rawData = (const uint8_t *)&config;
  int totalSize = sizeof(ModelConfig);
  int bytesSent = 0;
  uint8_t chunkIdx = 0;
  uint8_t totalChunks = (totalSize + 239) / 240;
  uint16_t transferId = ++nextConfigTransferId;
  if (transferId == 0) transferId = ++nextConfigTransferId;

  if (SerialInterface::isModuleEnabled(SerialInterface::Module::EspNow)) {
  SerialInterface::printDebug(SerialInterface::Module::EspNow, "[ESP-NOW] Sende Modellkonfiguration an Peer (%d Bytes in %d Chunks)...", totalSize, totalChunks);
  }

  while (bytesSent < totalSize) {
    ESPNowTransferMessage msg;
    memset(&msg, 0, sizeof(msg));
    msg.packetType = MSG_TYPE_CONFIG_DATA;
    msg.chunkIndex = chunkIdx;
    msg.totalChunks = totalChunks;
    msg.transferId = transferId;
    int bytesToCopy = min(240, totalSize - bytesSent);
    msg.dataLength = bytesToCopy;
    memcpy(msg.payload, rawData + bytesSent, bytesToCopy);

    esp_now_send(peer_mac, (uint8_t *)&msg, sizeof(msg));
    bytesSent += bytesToCopy;
    chunkIdx++;

    delay(20);
  }

  if (SerialInterface::isModuleEnabled(SerialInterface::Module::EspNow)) {
  SerialInterface::printDebug(SerialInterface::Module::EspNow, "[ESP-NOW] Modellkonfiguration erfolgreich an Peer gesendet.");
  }
}

/**
 * @brief Startet den asynchronen, nicht-blockierenden Konfigurationsversand.
 */
void trigger_async_model_config_send(const ModelConfig &config, const uint8_t *peer_mac) {
  if (!peer_mac) return;
  if (peer_mac[0] == 0 && peer_mac[1] == 0 && peer_mac[2] == 0 &&
      peer_mac[3] == 0 && peer_mac[4] == 0 && peer_mac[5] == 0) {
  if (SerialInterface::isModuleEnabled(SerialInterface::Module::EspNow)) {
    SerialInterface::printDebug(SerialInterface::Module::EspNow, "[ESP-NOW ERROR] Abbruch: Keine Ziel-MAC zugewiesen!");
  }
    return;
  }

  asyncConfigCopy = config;
  memcpy(asyncTargetMac, peer_mac, 6);
  asyncBytesSent = 0;
  asyncChunkIdx = 0;
  asyncTotalChunks = (sizeof(ModelConfig) + 239) / 240;
  asyncTransferId = ++nextConfigTransferId;
  if (asyncTransferId == 0) asyncTransferId = ++nextConfigTransferId;
  isSendingConfigAsync = true;
  lastAsyncChunkTime = millis();

  if (SerialInterface::isModuleEnabled(SerialInterface::Module::EspNow)) {
  SerialInterface::printDebug(SerialInterface::Module::EspNow, "[ESP-NOW] Asynchroner Config-Versand gestartet...");
  }
}

/**
 * @brief Zyklische Aktualisierungsfunktion fuer den asynchronen Versand (muss im loop() aufgerufen werden).
 */
void update_async_model_config_sender(void) {
  process_pending_received_config();

  if (!isSendingConfigAsync) return;

  unsigned long now = millis();
  if (now - lastAsyncChunkTime >= 20) {
    lastAsyncChunkTime = now;

    int totalSize = sizeof(ModelConfig);
    if (asyncBytesSent < totalSize) {
      const uint8_t *rawData = (const uint8_t *)&asyncConfigCopy;

      ESPNowTransferMessage msg;
      memset(&msg, 0, sizeof(msg));
      msg.packetType = MSG_TYPE_CONFIG_DATA;
      msg.chunkIndex = asyncChunkIdx;
      msg.totalChunks = asyncTotalChunks;
      msg.transferId = asyncTransferId;

      int bytesToCopy = min(240, totalSize - asyncBytesSent);
      msg.dataLength = bytesToCopy;
      memcpy(msg.payload, rawData + asyncBytesSent, bytesToCopy);

      esp_now_send(asyncTargetMac, (uint8_t *)&msg, sizeof(msg));

      asyncBytesSent += bytesToCopy;
      asyncChunkIdx++;
    } else {
      isSendingConfigAsync = false;
  if (SerialInterface::isModuleEnabled(SerialInterface::Module::EspNow)) {
      SerialInterface::printDebug(SerialInterface::Module::EspNow, "[ESP-NOW] Asynchroner Config-Versand erfolgreich abgeschlossen.");
  }
    }
  }
}
#pragma endregion

#pragma region TOP_BAR_UI_MANAGEMENT
/**
 * @brief Event-Callback bei Klick auf einen Top-Bar Button (Modell-Wechsel oder Verbindungsaufbau).
 * @param e Zeiger auf das ausgeloeste LVGL-Ereignis.
 */
void multi_model_btn_cb(lv_event_t *e) {
  int modelIdx = (int)(intptr_t)lv_event_get_user_data(e);
  if (SerialInterface::isModuleEnabled(SerialInterface::Module::UI)) {
  SerialInterface::printDebug(SerialInterface::Module::UI, "[TOP-BAR DEBUG] Button geklickt fuer Modell-Index: %d", modelIdx);
  }

  if (modelIdx < 0 || modelIdx >= MAX_PAIRED_MODELS || !pairedModels[modelIdx].isPaired) {
  if (SerialInterface::isModuleEnabled(SerialInterface::Module::UI)) {
    SerialInterface::printDebug(SerialInterface::Module::UI, "[TOP-BAR DEBUG] Ungueltiger Modell-Index oder nicht gepairt.");
  }
    return;
  }

  if (activeModelIndex == modelIdx) {
  if (SerialInterface::isModuleEnabled(SerialInterface::Module::UI)) {
    SerialInterface::printDebug(SerialInterface::Module::UI, "[TOP-BAR DEBUG] Aktives Modell %d abgemeldet (Trennung).", modelIdx);
  }
    activeModelIndex = -1;
    hasTelemetry = false;
    remotifyControlReady = false;
    remotifySession = 0;
    memset(&incomingTelemetry, 0, sizeof(TelemetryMessage));
    memset(receiverMAC, 0, 6);
    on_model_page_active_model_changed(-1);
    lv_async_call(notify_model_switch_async_cb, (void *)(intptr_t)(-1));
  } else {
  if (SerialInterface::isModuleEnabled(SerialInterface::Module::UI)) {
    SerialInterface::printDebug(SerialInterface::Module::UI, "[TOP-BAR DEBUG] Modell %d als aktiv ausgewaehlt ('%s').",
                                 modelIdx, get_display_model_name(modelIdx));
  }
    activeModelIndex = modelIdx;
    memcpy(receiverMAC, pairedModels[modelIdx].macAddress, 6);
    if (!requestRemotifyModelFromPeer(receiverMAC)) {
      SerialInterface::printError(
          "[REMOTIFY] Modellabfrage konnte nicht gestartet werden.");
    }
    if (pairedModels[modelIdx].hasTelemetry) {
      incomingTelemetry = pairedModels[modelIdx].telemetry;
      hasTelemetry = true;
      lastTelemetryTime = pairedModels[modelIdx].lastTelemetryTime;
    } else {
      hasTelemetry = false;
    }
    on_model_page_active_model_changed(modelIdx);
    lv_async_call(notify_model_switch_async_cb, (void *)(intptr_t)modelIdx);
  }
}

/**
 * @brief Zeigt bis zu fuenf nach Prioritaet sortierte Modelle mit aktuellem Status.
 * @param parent_cont Zeiger auf den uebergeordneten Container der Top-Bar.
 */
void update_top_bar_ui(lv_obj_t *parent_cont) {
  if (!parent_cont) return;

  static bool initialized = false;
  if (!initialized) {
  if (SerialInterface::isModuleEnabled(SerialInterface::Module::UI)) {
    SerialInterface::printDebug(SerialInterface::Module::UI, "[TOP-BAR DEBUG] Initialisiere Top-Bar Buttons...");
  }
    lv_obj_clean(parent_cont);
    lv_obj_set_flex_flow(parent_cont, LV_FLEX_FLOW_ROW);
    lv_obj_set_style_pad_all(parent_cont, 0, 0);
    lv_obj_set_style_pad_column(parent_cont, 1, 0);

    for (int i = 0; i < MAX_VISIBLE_TOP_BAR; i++) {
      model_btn_array[i] = lv_button_create(parent_cont);
      lv_obj_set_flex_grow(model_btn_array[i], 1);
      lv_obj_set_height(model_btn_array[i], 24);
      lv_obj_set_style_pad_all(model_btn_array[i], 0, 0);
      lv_obj_set_style_radius(model_btn_array[i], 0, 0);

      lv_obj_t *lbl = lv_label_create(model_btn_array[i]);
      lv_obj_center(lbl);
      lv_obj_add_event_cb(model_btn_array[i], multi_model_btn_cb, LV_EVENT_CLICKED, (void*)(intptr_t)(-1));
    }
    initialized = true;
  }

  update_pairing_manager();

  int activeIndices[MAX_PAIRED_MODELS];
  int activeCount = 0;
  if (SerialInterface::isModuleEnabled(SerialInterface::Module::UI)) {
  SerialInterface::printDebug(SerialInterface::Module::UI, "[TOP-BAR DEBUG] === Verfuegbarkeit (Count: %d) ===", pairedModelCount);
  for (int i = 0; i < MAX_PAIRED_MODELS; i++) {
    if (pairedModels[i].isPaired) {
      portENTER_CRITICAL(&availabilityMux);
      const bool seen = pairedModels[i].hasAvailability;
      const unsigned long age = millis() - pairedModels[i].lastAvailabilityTime;
      const bool busy = pairedModels[i].isOccupiedByOther;
      portEXIT_CRITICAL(&availabilityMux);
      SerialInterface::printDebug(SerialInterface::Module::UI, "[TOP-BAR DEBUG] [%d] '%s' | Status empfangen: %s | Alter: %lu ms | BUSY: %s",
                                   i,
                                   get_display_model_name(i),
                                   seen ? "JA" : "NEIN",
                                   seen ? age : 0,
                                   busy ? "JA" : "NEIN");
    }
  }
  }

  for (int i = 0; i < MAX_PAIRED_MODELS; i++) {
    if (!pairedModels[i].isPaired) continue;

    portENTER_CRITICAL(&availabilityMux);
    const bool available = pairedModels[i].hasAvailability &&
        millis() - pairedModels[i].lastAvailabilityTime <= 2000U;
    portEXIT_CRITICAL(&availabilityMux);
    if (available) {
      activeIndices[activeCount++] = i;
    }
  }

  for (int i = 0; i < activeCount - 1; i++) {
    for (int j = i + 1; j < activeCount; j++) {
      if (pairedModels[activeIndices[j]].sortOrder < pairedModels[activeIndices[i]].sortOrder) {
        int temp = activeIndices[i];
        activeIndices[i] = activeIndices[j];
        activeIndices[j] = temp;
      }
    }
  }

  if (activeCount == 0) {
    lv_obj_set_hidden(model_btn_array[0], false);
    lv_obj_remove_event_cb(model_btn_array[0], multi_model_btn_cb);

    lv_obj_t *lbl = lv_obj_get_child(model_btn_array[0], 0);
    if (lbl) lv_label_set_text(lbl, "Kein Signal / Bereit");
    lv_obj_set_style_bg_color(model_btn_array[0], lv_palette_darken(LV_PALETTE_GREY, 2), 0);

    for (int slot = 1; slot < MAX_VISIBLE_TOP_BAR; slot++) {
      lv_obj_set_hidden(model_btn_array[slot], true);
    }
  } else {
    for (int slot = 0; slot < MAX_VISIBLE_TOP_BAR; slot++) {
      if (slot < activeCount) {
        int modelIdx = activeIndices[slot];
        lv_obj_set_hidden(model_btn_array[slot], false);

        lv_obj_remove_event_cb(model_btn_array[slot], multi_model_btn_cb);
        lv_obj_add_event_cb(model_btn_array[slot], multi_model_btn_cb, LV_EVENT_CLICKED, (void*)(intptr_t)modelIdx);

        lv_obj_t *lbl = lv_obj_get_child(model_btn_array[slot], 0);
        char buf[64];
        const char *dispName = get_display_model_name(modelIdx);

        portENTER_CRITICAL(&availabilityMux);
        const bool occupiedByOther = pairedModels[modelIdx].isOccupiedByOther;
        portEXIT_CRITICAL(&availabilityMux);

        if (occupiedByOther) {
          snprintf(buf, sizeof(buf), "%s (BUSY)", dispName);
          lv_obj_set_style_bg_color(model_btn_array[slot], lv_palette_main(LV_PALETTE_ORANGE), 0);
        } else if (modelIdx == activeModelIndex) {
          int8_t rssi = pairedModels[modelIdx].telemetry.rssi;
          if (pairedModels[modelIdx].hasTelemetry &&
              millis() - pairedModels[modelIdx].lastTelemetryTime <= 2000U &&
              rssi > -127 && rssi < 0) {
            snprintf(buf, sizeof(buf), "%s (%d dBm)", dispName, rssi);
            if (rssi >= -55) {
              lv_obj_set_style_bg_color(model_btn_array[slot], lv_palette_main(LV_PALETTE_GREEN), 0);
            } else if (rssi >= -67) {
              lv_obj_set_style_bg_color(model_btn_array[slot], lv_palette_main(LV_PALETTE_LIME), 0);
            } else if (rssi >= -75) {
              lv_obj_set_style_bg_color(model_btn_array[slot], lv_palette_main(LV_PALETTE_ORANGE), 0);
            } else {
              lv_obj_set_style_bg_color(model_btn_array[slot], lv_palette_main(LV_PALETTE_RED), 0);
            }
          } else {
            snprintf(buf, sizeof(buf), "%s (RSSI --)", dispName);
            lv_obj_set_style_bg_color(model_btn_array[slot], lv_palette_main(LV_PALETTE_GREY), 0);
          }
        } else {
          snprintf(buf, sizeof(buf), "%s (IDLE)", dispName);
          lv_obj_set_style_bg_color(model_btn_array[slot], lv_palette_main(LV_PALETTE_GREY), 0);
        }
        if (lbl) lv_label_set_text(lbl, buf);
      } else {
        lv_obj_set_hidden(model_btn_array[slot], true);
      }
    }
  }
  print_vram_status_comm("UPDATE_TOP_BAR_UI");
}
#pragma endregion
#pragma once
#include <Arduino.h>
#include <stddef.h>
#include <stdint.h>

namespace remotify {

static constexpr uint32_t kMagic = 0x46544D52U; // "RMTF" little-endian on the wire
static constexpr uint8_t kVersion = 2;
static constexpr size_t kMacSize = 6;
static constexpr size_t kChannelCount = 24;
static constexpr size_t kFrameHeaderSize = 24;
static constexpr size_t kFrameCrcSize = 4;
static constexpr size_t kChunkPayloadSize = 200;
static constexpr uint32_t kLiveTimeoutMs = 500;
static constexpr uint32_t kAckTimeoutMs = 500;
static constexpr uint8_t kRetryCount = 3;
static constexpr size_t kModelMetadataSize = 62;
static constexpr size_t kChannelDefinitionHeaderSize = 16;
static constexpr size_t kStateNameSize = 16;
static constexpr size_t kMaximumModelSize =
    kModelMetadataSize + kChannelCount *
        (kChannelDefinitionHeaderSize + 20U * kStateNameSize);

struct ModelDefinition;

enum class MessageType : uint8_t {
  Hello = 0x01,
  Ack = 0x02,
  ModelInfo = 0x10,
  ModelGet = 0x11,
  ModelPatch = 0x12,
  ModelBegin = 0x13,
  ModelChunk = 0x14,
  ModelCommit = 0x15,
  ModelPatchStatus = 0x16,
  ControlAccept = 0x20,
  ControlReady = 0x21,
  LiveControl = 0x30,
  Telemetry = 0x31,
  Availability = 0x32,
  ModelLock = 0x40,
  ModelLockStatus = 0x41,
  ModelReserve = 0x42,
  ModelReserveStatus = 0x43,
};

static constexpr size_t kAvailabilityPayloadSize = 19;
static constexpr uint8_t kAvailabilityOccupied = 0x01;
static constexpr uint8_t kAvailabilityReserved = 0x02;

enum class GearboxMode : uint8_t {
  Auto = 0,
  Manual = 1,
};

enum class PairingAction : uint8_t {
  Discover = 1,
  Confirm = 2,
  Accepted = 3,
};

enum class AccessAction : uint8_t {
  Acquire = 1,
  Release = 2,
};

enum class OperationResult : uint8_t {
  Accepted = 0,
  StaleRevision = 1,
  Locked = 2,
  Invalid = 3,
  Unauthorized = 4,
  Busy = 5,
  StorageFailure = 6,
  Timeout = 7,
  SendFailure = 8,
};

struct PairingControl {
  uint8_t action;
  uint8_t targetMac[kMacSize];
  uint32_t nonce;
  char modelName[16];
  char senderName[16];
};

struct FrameHeader {
  uint32_t magic;
  uint8_t version;
  uint8_t type;
  uint16_t payloadLength;
  uint32_t session;
  uint32_t sequence;
  uint32_t transaction;
  uint32_t reserved;
};

struct LiveControl {
  uint8_t modelMac[kMacSize];
  uint32_t modelRevision;
  uint32_t sequence;
  uint8_t gearboxMode;
  uint8_t forwardGearLimit;
  uint32_t activeMask;
  uint16_t channelPwm[kChannelCount];
};

struct Telemetry {
  uint8_t modelMac[kMacSize];
  uint32_t modelRevision;
  uint32_t sequence;
  uint16_t statusFlags;
  uint8_t gearboxMode;
  uint8_t reserved;
  uint16_t actualGearPwm;
  int16_t rssi;
};

struct ModelChunk {
  uint16_t index;
  uint16_t totalChunks;
  uint32_t totalLength;
  uint32_t totalCrc;
  uint8_t dataLength;
  uint8_t data[kChunkPayloadSize];
};

struct ModelPatch {
  uint8_t modelMac[kMacSize];
  uint32_t baseRevision;
  uint8_t channelId;
  uint8_t fieldId;
  uint8_t elementIndex;
  uint8_t valueLength;
  uint8_t value[32];
};

struct AccessRequest {
  uint8_t modelMac[kMacSize];
  uint8_t action;
};

struct OperationStatus {
  uint8_t modelMac[kMacSize];
  uint8_t requestType;
  OperationResult result;
  uint32_t revision;
  uint32_t fingerprint;
  uint8_t ownerMac[kMacSize];
};

struct ControlAcceptance {
  uint8_t modelMac[kMacSize];
  uint32_t modelRevision;
  uint32_t modelFingerprint;
};

struct ControlReady : ControlAcceptance {
  uint8_t accepted;
};

inline void putU16le(uint8_t *p, uint16_t v) {
  p[0] = static_cast<uint8_t>(v);
  p[1] = static_cast<uint8_t>(v >> 8);
}
inline void putU32le(uint8_t *p, uint32_t v) {
  p[0] = static_cast<uint8_t>(v);
  p[1] = static_cast<uint8_t>(v >> 8);
  p[2] = static_cast<uint8_t>(v >> 16);
  p[3] = static_cast<uint8_t>(v >> 24);
}
inline uint16_t getU16le(const uint8_t *p) {
  return static_cast<uint16_t>(p[0] | (static_cast<uint16_t>(p[1]) << 8));
}
inline uint32_t getU32le(const uint8_t *p) {
  return static_cast<uint32_t>(p[0]) |
         (static_cast<uint32_t>(p[1]) << 8) |
         (static_cast<uint32_t>(p[2]) << 16) |
         (static_cast<uint32_t>(p[3]) << 24);
}

uint32_t crc32(const uint8_t *data, size_t length);
bool encodeHeader(uint8_t *frame, size_t frameCapacity, size_t *frameSize,
                  uint8_t type, uint16_t payloadLength, uint32_t session,
                  uint32_t sequence, uint32_t transaction,
                  const uint8_t *payload);
bool decodeHeader(const uint8_t *frame, size_t frameSize, FrameHeader *header,
                  const uint8_t **payload);
bool validatePwm(uint16_t pwm);
bool encodeLiveControl(uint8_t *frame, size_t frameCapacity, size_t *frameSize,
                       uint32_t session, uint32_t sequence,
                       const LiveControl &live);
bool decodeLiveControl(const uint8_t *frame, size_t frameSize, LiveControl *live,
                       uint32_t *session, uint32_t *sequence);
bool encodePairingControl(uint8_t *frame, size_t frameCapacity, size_t *frameSize,
                          uint8_t messageType, uint32_t sequence,
                          const PairingControl &pairing);
bool decodePairingControl(const uint8_t *frame, size_t frameSize,
                          uint8_t expectedMessageType, PairingControl *pairing,
                          uint32_t *sequence);
bool encodeModelDefinition(uint8_t *data, size_t capacity, size_t *written,
                           const ModelDefinition &definition);
bool decodeModelDefinition(const uint8_t *data, size_t length,
                           ModelDefinition *definition);
bool encodeModelChunk(uint8_t *frame, size_t frameCapacity, size_t *frameSize,
                      uint32_t session, uint32_t transaction,
                      const ModelChunk &chunk);
bool decodeModelChunk(const uint8_t *frame, size_t frameSize,
                      ModelChunk *chunk, uint32_t *session,
                      uint32_t *transaction);
bool encodeModelPatch(uint8_t *frame, size_t frameCapacity,
                      size_t *frameSize, uint32_t session,
                      uint32_t sequence, uint32_t transaction,
                      const ModelPatch &patch);
bool decodeModelPatch(const uint8_t *frame, size_t frameSize,
                      ModelPatch *patch, uint32_t *session,
                      uint32_t *sequence, uint32_t *transaction);
bool encodeAccessRequest(uint8_t *frame, size_t frameCapacity,
                         size_t *frameSize, uint8_t messageType,
                         uint32_t session, uint32_t sequence,
                         uint32_t transaction, const AccessRequest &request);
bool decodeAccessRequest(const uint8_t *frame, size_t frameSize,
                         uint8_t expectedMessageType, AccessRequest *request,
                         uint32_t *session, uint32_t *sequence,
                         uint32_t *transaction);
bool encodeOperationStatus(uint8_t *frame, size_t frameCapacity,
                           size_t *frameSize, uint32_t session,
                           uint32_t sequence, uint32_t transaction,
                           const OperationStatus &status);
bool decodeOperationStatus(const uint8_t *frame, size_t frameSize,
                           uint8_t expectedMessageType,
                           OperationStatus *status, uint32_t *session,
                           uint32_t *sequence, uint32_t *transaction);
bool encodeControlAcceptance(uint8_t *frame, size_t frameCapacity,
                             size_t *frameSize, uint32_t session,
                             uint32_t sequence,
                             const ControlAcceptance &acceptance);
bool decodeControlAcceptance(const uint8_t *frame, size_t frameSize,
                             ControlAcceptance *acceptance);
bool encodeControlReady(uint8_t *frame, size_t frameCapacity,
                        size_t *frameSize, uint32_t session,
                        uint32_t sequence, const ControlReady &ready);
bool decodeControlReady(const uint8_t *frame, size_t frameSize,
                        ControlReady *ready);
bool encodeTelemetry(uint8_t *frame, size_t frameCapacity,
                     size_t *frameSize, uint32_t session,
                     const Telemetry &telemetry);
bool decodeTelemetry(const uint8_t *frame, size_t frameSize,
                     Telemetry *telemetry, uint32_t *session);

} // namespace remotify

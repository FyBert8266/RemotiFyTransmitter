#include "RemotiFyProtocol.h"
#include "RemotiFyModel.h"
#include <string.h>

namespace remotify {

uint32_t crc32(const uint8_t *data, size_t length) {
  uint32_t crc = 0xFFFFFFFFU;
  for (size_t i = 0; i < length; ++i) {
    crc ^= data[i];
    for (uint8_t bit = 0; bit < 8; ++bit) {
      crc = (crc >> 1) ^ ((crc & 1U) ? 0xEDB88320U : 0U);
    }
  }
  return ~crc;
}

bool encodeHeader(uint8_t *frame, size_t frameCapacity, size_t *frameSize,
                  uint8_t type, uint16_t payloadLength, uint32_t session,
                  uint32_t sequence, uint32_t transaction,
                  const uint8_t *payload) {
  if (!frame || !frameSize || (!payload && payloadLength != 0) ||
      payloadLength > 221U || frameCapacity < kFrameHeaderSize + payloadLength + kFrameCrcSize) {
    return false;
  }
  putU32le(frame + 0, kMagic);
  frame[4] = kVersion;
  frame[5] = type;
  putU16le(frame + 6, payloadLength);
  putU32le(frame + 8, session);
  putU32le(frame + 12, sequence);
  putU32le(frame + 16, transaction);
  putU32le(frame + 20, 0);
  if (payloadLength) memcpy(frame + kFrameHeaderSize, payload, payloadLength);
  const size_t crcOffset = kFrameHeaderSize + payloadLength;
  putU32le(frame + crcOffset, crc32(frame, crcOffset));
  *frameSize = crcOffset + kFrameCrcSize;
  return true;
}

bool decodeHeader(const uint8_t *frame, size_t frameSize, FrameHeader *header,
                  const uint8_t **payload) {
  if (!frame || !header || frameSize < kFrameHeaderSize + kFrameCrcSize) return false;
  header->magic = getU32le(frame);
  header->version = frame[4];
  header->type = frame[5];
  header->payloadLength = getU16le(frame + 6);
  header->session = getU32le(frame + 8);
  header->sequence = getU32le(frame + 12);
  header->transaction = getU32le(frame + 16);
  header->reserved = getU32le(frame + 20);
  if (header->magic != kMagic || header->version != kVersion || header->reserved != 0) return false;
  if (frameSize != kFrameHeaderSize + header->payloadLength + kFrameCrcSize) return false;
  const size_t crcOffset = kFrameHeaderSize + header->payloadLength;
  if (getU32le(frame + crcOffset) != crc32(frame, crcOffset)) return false;
  if (payload) *payload = header->payloadLength ? frame + kFrameHeaderSize : nullptr;
  return true;
}

bool validatePwm(uint16_t pwm) { return pwm >= 1000U && pwm <= 2000U; }

bool encodeLiveControl(uint8_t *frame, size_t frameCapacity, size_t *frameSize,
                       uint32_t session, uint32_t sequence,
                       const LiveControl &live) {
  uint8_t payload[68];
  memcpy(payload, live.modelMac, kMacSize);
  putU32le(payload + 6, live.modelRevision);
  putU32le(payload + 10, live.sequence);
  payload[14] = live.gearboxMode;
  payload[15] = live.forwardGearLimit;
  putU32le(payload + 16, live.activeMask);
  for (size_t i = 0; i < kChannelCount; ++i) {
    if (!validatePwm(live.channelPwm[i]) &&
        live.channelPwm[i] != 0) return false;
    putU16le(payload + 20 + i * 2, live.channelPwm[i]);
  }
  if (live.sequence != sequence) return false;
  return encodeHeader(frame, frameCapacity, frameSize,
                      static_cast<uint8_t>(MessageType::LiveControl),
                      static_cast<uint16_t>(sizeof(payload)), session,
                      sequence, 0, payload);
}

bool decodeLiveControl(const uint8_t *frame, size_t frameSize, LiveControl *live,
                       uint32_t *session, uint32_t *sequence) {
  if (!live) return false;
  FrameHeader header;
  const uint8_t *payload = nullptr;
  if (!decodeHeader(frame, frameSize, &header, &payload)) return false;
  if (header.type != static_cast<uint8_t>(MessageType::LiveControl) ||
      header.payloadLength != 68U || !payload) return false;
  memcpy(live->modelMac, payload, kMacSize);
  live->modelRevision = getU32le(payload + 6);
  live->sequence = getU32le(payload + 10);
  live->gearboxMode = payload[14];
  live->forwardGearLimit = payload[15];
  live->activeMask = getU32le(payload + 16);
  if (live->gearboxMode > 1U || live->forwardGearLimit > 4U ||
      live->activeMask != (live->activeMask & 0xFFFFFFU)) return false;
  for (size_t i = 0; i < kChannelCount; ++i) {
    live->channelPwm[i] = getU16le(payload + 20 + i * 2);
    if ((live->activeMask & (1UL << i)) && !validatePwm(live->channelPwm[i])) return false;
  }
  if (session) *session = header.session;
  if (sequence) *sequence = header.sequence;
  if (live->sequence != header.sequence) return false;
  return true;
}

bool encodePairingControl(uint8_t *frame, size_t frameCapacity, size_t *frameSize,
                          uint8_t messageType, uint32_t sequence,
                          const PairingControl &pairing) {
  const bool hello = messageType == static_cast<uint8_t>(MessageType::Hello);
  const bool ack = messageType == static_cast<uint8_t>(MessageType::Ack);
  if ((!hello && !ack) ||
      (hello && pairing.action != static_cast<uint8_t>(PairingAction::Discover) &&
       pairing.action != static_cast<uint8_t>(PairingAction::Confirm)) ||
      (ack && pairing.action != static_cast<uint8_t>(PairingAction::Accepted))) {
    return false;
  }

  uint8_t payload[43] = {0};
  payload[0] = pairing.action;
  memcpy(payload + 1, pairing.targetMac, kMacSize);
  putU32le(payload + 7, pairing.nonce);
  memcpy(payload + 11, pairing.modelName, sizeof(pairing.modelName));
  memcpy(payload + 27, pairing.senderName, sizeof(pairing.senderName));
  return encodeHeader(frame, frameCapacity, frameSize, messageType,
                      sizeof(payload), pairing.nonce, sequence, 0, payload);
}

bool decodePairingControl(const uint8_t *frame, size_t frameSize,
                          uint8_t expectedMessageType, PairingControl *pairing,
                          uint32_t *sequence) {
  if (!pairing) return false;
  FrameHeader header;
  const uint8_t *payload = nullptr;
  if (!decodeHeader(frame, frameSize, &header, &payload) ||
      header.type != expectedMessageType || header.payloadLength != 43U ||
      !payload) {
    return false;
  }

  pairing->action = payload[0];
  memcpy(pairing->targetMac, payload + 1, kMacSize);
  pairing->nonce = getU32le(payload + 7);
  memcpy(pairing->modelName, payload + 11, sizeof(pairing->modelName));
  memcpy(pairing->senderName, payload + 27, sizeof(pairing->senderName));
  pairing->modelName[sizeof(pairing->modelName) - 1] = '\0';
  pairing->senderName[sizeof(pairing->senderName) - 1] = '\0';

  if (pairing->nonce == 0 || header.session != pairing->nonce) return false;
  if (expectedMessageType == static_cast<uint8_t>(MessageType::Hello)) {
    if (pairing->action != static_cast<uint8_t>(PairingAction::Discover) &&
        pairing->action != static_cast<uint8_t>(PairingAction::Confirm)) return false;
  } else if (pairing->action != static_cast<uint8_t>(PairingAction::Accepted)) {
    return false;
  }
  if (sequence) *sequence = header.sequence;
  return true;
}

bool encodeModelDefinition(uint8_t *data, size_t capacity, size_t *written,
                           const ModelDefinition &definition) {
  if (!data || !written || capacity < kModelMetadataSize ||
      !validateModelDefinition(definition) ||
      calculateModelFingerprint(definition) != definition.fingerprint) {
    return false;
  }
  size_t offset = 0;
  memcpy(data + offset, definition.modelMac, kMacSize);
  offset += kMacSize;
  memcpy(data + offset, definition.modelName, sizeof(definition.modelName));
  offset += sizeof(definition.modelName);
  putU32le(data + offset, definition.revision);
  offset += 4;
  putU32le(data + offset, definition.fingerprint);
  offset += 4;
  data[offset++] = definition.modelDefinitionLocked;
  memcpy(data + offset, definition.ownerMac, kMacSize);
  offset += kMacSize;
  data[offset++] = definition.reserved;
  memcpy(data + offset, definition.reservedOwnerMac, kMacSize);
  offset += kMacSize;

  for (size_t i = 0; i < kChannelCount; ++i) {
    const ChannelDefinition &channel = definition.channels[i];
    if (capacity - offset < kChannelDefinitionHeaderSize +
                                channel.stateCount * kStateNameSize) {
      return false;
    }
    data[offset++] = channel.channelId;
    data[offset++] = channel.active;
    data[offset++] = static_cast<uint8_t>(channel.role);
    data[offset++] = static_cast<uint8_t>(channel.type);
    putU16le(data + offset, static_cast<uint16_t>(channel.constrainMin));
    offset += 2;
    putU16le(data + offset, static_cast<uint16_t>(channel.constrainMax));
    offset += 2;
    putU16le(data + offset, static_cast<uint16_t>(channel.centerOffset));
    offset += 2;
    data[offset++] = static_cast<uint8_t>(channel.failsafeMode);
    putU16le(data + offset, channel.failsafeValue);
    offset += 2;
    data[offset++] = channel.otaLocked;
    data[offset++] = channel.stateCount;
    for (uint8_t state = 0; state < channel.stateCount; ++state) {
      memcpy(data + offset, channel.stateName[state], kStateNameSize);
      offset += kStateNameSize;
    }
  }
  *written = offset;
  return true;
}

bool decodeModelDefinition(const uint8_t *data, size_t length,
                           ModelDefinition *definition) {
  if (!data || !definition || length < kModelMetadataSize ||
      length > kMaximumModelSize) {
    return false;
  }
  memset(definition, 0, sizeof(*definition));
  size_t offset = 0;
  memcpy(definition->modelMac, data + offset, kMacSize);
  offset += kMacSize;
  memcpy(definition->modelName, data + offset, sizeof(definition->modelName));
  offset += sizeof(definition->modelName);
  definition->modelName[sizeof(definition->modelName) - 1] = '\0';
  definition->revision = getU32le(data + offset);
  offset += 4;
  definition->fingerprint = getU32le(data + offset);
  offset += 4;
  definition->modelDefinitionLocked = data[offset++];
  memcpy(definition->ownerMac, data + offset, kMacSize);
  offset += kMacSize;
  definition->reserved = data[offset++];
  memcpy(definition->reservedOwnerMac, data + offset, kMacSize);
  offset += kMacSize;

  for (size_t i = 0; i < kChannelCount; ++i) {
    if (length - offset < kChannelDefinitionHeaderSize) return false;
    ChannelDefinition &channel = definition->channels[i];
    channel.channelId = data[offset++];
    channel.active = data[offset++];
    channel.role = static_cast<ChannelRole>(data[offset++]);
    channel.type = static_cast<ChannelType>(data[offset++]);
    channel.constrainMin = static_cast<int16_t>(getU16le(data + offset));
    offset += 2;
    channel.constrainMax = static_cast<int16_t>(getU16le(data + offset));
    offset += 2;
    channel.centerOffset = static_cast<int16_t>(getU16le(data + offset));
    offset += 2;
    channel.failsafeMode = static_cast<FailsafeMode>(data[offset++]);
    channel.failsafeValue = getU16le(data + offset);
    offset += 2;
    channel.otaLocked = data[offset++];
    channel.stateCount = data[offset++];
    if (channel.stateCount > 20U ||
        length - offset < channel.stateCount * kStateNameSize) {
      return false;
    }
    for (uint8_t state = 0; state < channel.stateCount; ++state) {
      memcpy(channel.stateName[state], data + offset, kStateNameSize);
      channel.stateName[state][kStateNameSize - 1] = '\0';
      offset += kStateNameSize;
      const uint32_t numerator = (2U * state + 1U) * 1000U;
      channel.statePwm[state] = static_cast<uint16_t>(
          1000U + (numerator + channel.stateCount) /
                      (2U * channel.stateCount));
    }
  }
  if (offset != length || !validateModelDefinition(*definition) ||
      calculateModelFingerprint(*definition) != definition->fingerprint) {
    return false;
  }
  return true;
}

bool encodeModelChunk(uint8_t *frame, size_t frameCapacity, size_t *frameSize,
                      uint32_t session, uint32_t transaction,
                      const ModelChunk &chunk) {
  if (chunk.dataLength > kChunkPayloadSize || chunk.totalChunks == 0 ||
      chunk.index >= chunk.totalChunks || chunk.totalLength == 0 ||
      chunk.totalLength > kMaximumModelSize) {
    return false;
  }
  const uint32_t expectedChunks =
      (chunk.totalLength + kChunkPayloadSize - 1U) / kChunkPayloadSize;
  const size_t expectedLength =
      chunk.index + 1U < chunk.totalChunks
          ? kChunkPayloadSize
          : chunk.totalLength - static_cast<uint32_t>(chunk.index) *
                                    kChunkPayloadSize;
  if (chunk.totalChunks != expectedChunks ||
      chunk.dataLength != expectedLength) {
    return false;
  }
  uint8_t payload[13 + kChunkPayloadSize];
  putU16le(payload, chunk.index);
  putU16le(payload + 2, chunk.totalChunks);
  putU32le(payload + 4, chunk.totalLength);
  putU32le(payload + 8, chunk.totalCrc);
  payload[12] = chunk.dataLength;
  memcpy(payload + 13, chunk.data, chunk.dataLength);
  return encodeHeader(frame, frameCapacity, frameSize,
                      static_cast<uint8_t>(MessageType::ModelChunk),
                      static_cast<uint16_t>(13U + chunk.dataLength), session,
                      chunk.index, transaction, payload);
}

bool decodeModelChunk(const uint8_t *frame, size_t frameSize,
                      ModelChunk *chunk, uint32_t *session,
                      uint32_t *transaction) {
  if (!chunk) return false;
  FrameHeader header = {};
  const uint8_t *payload = nullptr;
  if (!decodeHeader(frame, frameSize, &header, &payload) ||
      header.type != static_cast<uint8_t>(MessageType::ModelChunk) ||
      header.payloadLength < 13U || !payload) {
    return false;
  }
  ModelChunk decoded = {};
  decoded.index = getU16le(payload);
  decoded.totalChunks = getU16le(payload + 2);
  decoded.totalLength = getU32le(payload + 4);
  decoded.totalCrc = getU32le(payload + 8);
  decoded.dataLength = payload[12];
  if (decoded.dataLength > kChunkPayloadSize ||
      header.payloadLength != 13U + decoded.dataLength ||
      decoded.index != header.sequence) {
    return false;
  }
  memcpy(decoded.data, payload + 13, decoded.dataLength);
  const uint32_t expectedChunks =
      (decoded.totalLength + kChunkPayloadSize - 1U) / kChunkPayloadSize;
  const size_t expectedLength =
      decoded.index + 1U < decoded.totalChunks
          ? kChunkPayloadSize
          : decoded.totalLength - static_cast<uint32_t>(decoded.index) *
                                      kChunkPayloadSize;
  if (decoded.totalLength == 0 ||
      decoded.totalLength > kMaximumModelSize ||
      decoded.totalChunks != expectedChunks ||
      decoded.index >= decoded.totalChunks ||
      decoded.dataLength != expectedLength) {
    return false;
  }
  if (session) *session = header.session;
  if (transaction) *transaction = header.transaction;
  *chunk = decoded;
  return true;
}

bool encodeControlAcceptance(uint8_t *frame, size_t frameCapacity,
                             size_t *frameSize, uint32_t session,
                             uint32_t sequence,
                             const ControlAcceptance &acceptance) {
  uint8_t payload[14];
  memcpy(payload, acceptance.modelMac, kMacSize);
  putU32le(payload + 6, acceptance.modelRevision);
  putU32le(payload + 10, acceptance.modelFingerprint);
  return encodeHeader(frame, frameCapacity, frameSize,
                      static_cast<uint8_t>(MessageType::ControlAccept),
                      sizeof(payload), session, sequence, 0, payload);
}

bool decodeControlAcceptance(const uint8_t *frame, size_t frameSize,
                             ControlAcceptance *acceptance) {
  if (!acceptance) return false;
  FrameHeader header = {};
  const uint8_t *payload = nullptr;
  if (!decodeHeader(frame, frameSize, &header, &payload) ||
      header.type != static_cast<uint8_t>(MessageType::ControlAccept) ||
      header.payloadLength != 14U || !payload) {
    return false;
  }
  memcpy(acceptance->modelMac, payload, kMacSize);
  acceptance->modelRevision = getU32le(payload + 6);
  acceptance->modelFingerprint = getU32le(payload + 10);
  return true;
}

bool encodeControlReady(uint8_t *frame, size_t frameCapacity,
                        size_t *frameSize, uint32_t session,
                        uint32_t sequence, const ControlReady &ready) {
  uint8_t payload[15];
  memcpy(payload, ready.modelMac, kMacSize);
  putU32le(payload + 6, ready.modelRevision);
  putU32le(payload + 10, ready.modelFingerprint);
  payload[14] = ready.accepted ? 1U : 0U;
  return encodeHeader(frame, frameCapacity, frameSize,
                      static_cast<uint8_t>(MessageType::ControlReady),
                      sizeof(payload), session, sequence, 0, payload);
}

bool decodeControlReady(const uint8_t *frame, size_t frameSize,
                        ControlReady *ready) {
  if (!ready) return false;
  FrameHeader header = {};
  const uint8_t *payload = nullptr;
  if (!decodeHeader(frame, frameSize, &header, &payload) ||
      header.type != static_cast<uint8_t>(MessageType::ControlReady) ||
      header.payloadLength != 15U || !payload || payload[14] > 1U) {
    return false;
  }
  memcpy(ready->modelMac, payload, kMacSize);
  ready->modelRevision = getU32le(payload + 6);
  ready->modelFingerprint = getU32le(payload + 10);
  ready->accepted = payload[14];
  return true;
}

bool encodeTelemetry(uint8_t *frame, size_t frameCapacity,
                     size_t *frameSize, uint32_t session,
                     const Telemetry &telemetry) {
  if (telemetry.gearboxMode >
          static_cast<uint8_t>(GearboxMode::Manual) ||
      !validatePwm(telemetry.actualGearPwm)) {
    return false;
  }
  uint8_t payload[21];
  memcpy(payload, telemetry.modelMac, kMacSize);
  putU32le(payload + 6, telemetry.modelRevision);
  putU32le(payload + 10, telemetry.sequence);
  putU16le(payload + 14, telemetry.statusFlags);
  payload[16] = telemetry.gearboxMode;
  putU16le(payload + 17, telemetry.actualGearPwm);
  putU16le(payload + 19, static_cast<uint16_t>(telemetry.rssi));
  return encodeHeader(frame, frameCapacity, frameSize,
                      static_cast<uint8_t>(MessageType::Telemetry),
                      sizeof(payload), session, telemetry.sequence, 0,
                      payload);
}

bool decodeTelemetry(const uint8_t *frame, size_t frameSize,
                     Telemetry *telemetry, uint32_t *session) {
  if (!telemetry) return false;
  FrameHeader header = {};
  const uint8_t *payload = nullptr;
  if (!decodeHeader(frame, frameSize, &header, &payload) ||
      header.type != static_cast<uint8_t>(MessageType::Telemetry) ||
      header.payloadLength != 21U || !payload) {
    return false;
  }
  Telemetry decoded = {};
  memcpy(decoded.modelMac, payload, kMacSize);
  decoded.modelRevision = getU32le(payload + 6);
  decoded.sequence = getU32le(payload + 10);
  decoded.statusFlags = getU16le(payload + 14);
  decoded.gearboxMode = payload[16];
  decoded.actualGearPwm = getU16le(payload + 17);
  decoded.rssi = static_cast<int16_t>(getU16le(payload + 19));
  if (decoded.gearboxMode >
          static_cast<uint8_t>(GearboxMode::Manual) ||
      !validatePwm(decoded.actualGearPwm) ||
      decoded.sequence != header.sequence) {
    return false;
  }
  if (session) *session = header.session;
  *telemetry = decoded;
  return true;
}

} // namespace remotify

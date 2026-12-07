#include "RemotiFyModel.h"
#include <string.h>

namespace remotify {

static void hashByte(uint32_t *hash, uint8_t value) {
  *hash = (*hash ^ value) * 16777619U;
}

static void hashU16(uint32_t *hash, uint16_t value) {
  hashByte(hash, static_cast<uint8_t>(value));
  hashByte(hash, static_cast<uint8_t>(value >> 8));
}

static void hashU32(uint32_t *hash, uint32_t value) {
  hashByte(hash, static_cast<uint8_t>(value));
  hashByte(hash, static_cast<uint8_t>(value >> 8));
  hashByte(hash, static_cast<uint8_t>(value >> 16));
  hashByte(hash, static_cast<uint8_t>(value >> 24));
}

bool validateModelDefinition(const ModelDefinition &definition) {
  if (!memchr(definition.modelName, '\0', sizeof(definition.modelName)) ||
      definition.modelDefinitionLocked > 1U || definition.reserved > 1U ||
      (definition.modelLockedFields & ~LockModelName) != 0U) {
    return false;
  }
  for (uint8_t i = 0; i < 24; ++i) {
    const ChannelDefinition &ch = definition.channels[i];
    if (ch.channelId != i + 1U) return false;
    if (ch.active > 1U) return false;
    if (ch.type > static_cast<ChannelType>(2)) return false;
    if (ch.role > ChannelRole::MISC) return false;
    if (ch.constrainMin < -500 || ch.constrainMin > 0) return false;
    if (ch.constrainMax < 0 || ch.constrainMax > 500) return false;
    if (ch.centerOffset < -500 || ch.centerOffset > 500) return false;
    if (ch.failsafeMode > FailsafeMode::Value) return false;
    if (!validatePwm(ch.failsafeValue) ||
        (ch.otaLockedFields & ~0x03FFU) != 0U) return false;
    if (ch.stateCount > 20U) return false;
    if (ch.type == ChannelType::MultiState) {
      if (ch.active && ch.stateCount < 2U) return false;
    } else if (ch.stateCount != 0U) {
      return false;
    }
    for (uint8_t state = 0; state < ch.stateCount; ++state) {
      if (!memchr(ch.stateName[state], '\0', sizeof(ch.stateName[state]))) {
        return false;
      }
    }
  }
  return true;
}

bool validateSenderProfile(const SenderProfile &profile) {
  if (!memchr(profile.displayName, '\0', sizeof(profile.displayName))) {
    return false;
  }
  for (uint8_t i = 0; i < kChannelCount; ++i) {
    const ChannelProfile &channel = profile.channels[i];
    if (!memchr(channel.displayName, '\0', sizeof(channel.displayName)) ||
        channel.invert > 1U || channel.curveType > 2U ||
        channel.curveGain > 100U || channel.dampingForward > 100U ||
        channel.dampingReturn > 100U || channel.deadband > 100U ||
        channel.behaviour > 4U) {
      return false;
    }
  }
  return true;
}

uint32_t calculateModelFingerprint(const ModelDefinition &definition) {
  uint32_t hash = 2166136261U;
  for (uint8_t byte : definition.modelMac) hashByte(&hash, byte);
  for (char byte : definition.modelName) hashByte(&hash, static_cast<uint8_t>(byte));
  hashU16(&hash, definition.modelLockedFields);
  hashByte(&hash, definition.modelDefinitionLocked);
  for (uint8_t byte : definition.ownerMac) hashByte(&hash, byte);
  hashByte(&hash, definition.reserved);
  for (uint8_t byte : definition.reservedOwnerMac) hashByte(&hash, byte);
  for (const ChannelDefinition &channel : definition.channels) {
    hashByte(&hash, channel.channelId);
    hashByte(&hash, channel.active);
    hashByte(&hash, static_cast<uint8_t>(channel.role));
    hashByte(&hash, static_cast<uint8_t>(channel.type));
    hashU16(&hash, static_cast<uint16_t>(channel.constrainMin));
    hashU16(&hash, static_cast<uint16_t>(channel.constrainMax));
    hashU16(&hash, static_cast<uint16_t>(channel.centerOffset));
    hashByte(&hash, static_cast<uint8_t>(channel.failsafeMode));
    hashU16(&hash, channel.failsafeValue);
    hashU16(&hash, channel.otaLockedFields);
    hashByte(&hash, channel.stateCount);
    for (uint8_t state = 0; state < channel.stateCount; ++state) {
      for (char byte : channel.stateName[state]) {
        hashByte(&hash, static_cast<uint8_t>(byte));
      }
    }
  }
  return hash;
}

bool isModelChangeCompatible(const ModelDefinition &oldDefinition,
                             const ModelDefinition &newDefinition) {
  if (!validateModelDefinition(oldDefinition) || !validateModelDefinition(newDefinition)) return false;
  for (uint8_t i = 0; i < 24; ++i) {
    const ChannelDefinition &oldCh = oldDefinition.channels[i];
    const ChannelDefinition &newCh = newDefinition.channels[i];
    if (oldCh.channelId != newCh.channelId) return false;
    if (oldCh.type != newCh.type) return false;
    if (oldCh.active != newCh.active) return false;
  }
  return true;
}

void seedModelDefinitionFromFixedMapping(ModelDefinition *definition,
                                         const uint8_t stationMac[6]) {
  if (!definition || !stationMac) return;
  memset(definition, 0, sizeof(*definition));
  memcpy(definition->modelMac, stationMac, 6);
  strncpy(definition->modelName, "RemotiFy Model", sizeof(definition->modelName) - 1);
  definition->revision = 1;

  static const ChannelRole fixedRoles[16] = {
    ChannelRole::STEERING, ChannelRole::GEARBOX, ChannelRole::THROTTLE,
    ChannelRole::HORN, ChannelRole::LIGHT, ChannelRole::INDICATOR,
    ChannelRole::WINCH, ChannelRole::MISC, ChannelRole::NONE,
    ChannelRole::NONE, ChannelRole::NONE, ChannelRole::NONE,
    ChannelRole::NONE, ChannelRole::NONE, ChannelRole::NONE, ChannelRole::NONE
  };
  for (uint8_t i = 0; i < 24; ++i) {
    ChannelDefinition &ch = definition->channels[i];
    ch.channelId = i + 1U;
    ch.active = (i < 16U && fixedRoles[i] != ChannelRole::NONE) ? 1U : 0U;
    ch.role = (i < 16U) ? fixedRoles[i] : ChannelRole::NONE;
    ch.type = ChannelType::Analog;
    ch.constrainMin = -500;
    ch.constrainMax = 500;
    ch.centerOffset = 0;
    ch.failsafeMode = FailsafeMode::Hold;
    ch.failsafeValue = 1500U;
    ch.otaLockedFields = 0;
    if (i < 8U) {
      ch.otaLockedFields = LockActive | LockRole;
      if (i == 1U) ch.otaLockedFields |= LockType;
    }
    ch.stateCount = 0;
  }
  definition->fingerprint = calculateModelFingerprint(*definition);
}

uint16_t clampModelPwm(int32_t pwm) {
  if (pwm < 1000) return 1000;
  if (pwm > 2000) return 2000;
  return static_cast<uint16_t>(pwm);
}

} // namespace remotify

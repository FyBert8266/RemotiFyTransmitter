#pragma once
#include <stdint.h>
#include "RemotiFyProtocol.h"

namespace remotify {

enum class ChannelRole : uint8_t {
  NONE = 0, STEERING, THROTTLE, GEARBOX, LIGHT, INDICATOR,
  HORN, WINCH, MISC
};

enum class ChannelType : uint8_t {
  Analog = 0, Digital = 1, MultiState = 2
};

enum class FailsafeMode : uint8_t {
  Hold = 0, Value = 1
};

enum class ModelField : uint8_t {
  ModelName = 0,
  Active = 1,
  Role = 2,
  Type = 3,
  ConstrainMin = 4,
  ConstrainMax = 5,
  CenterOffset = 6,
  FailsafeMode = 7,
  FailsafeValue = 8,
  StateCount = 9,
  StateName = 10,
};

enum ModelFieldLock : uint16_t {
  LockModelName = 1U << 0,
  LockActive = 1U << 0,
  LockRole = 1U << 1,
  LockType = 1U << 2,
  LockConstrainMin = 1U << 3,
  LockConstrainMax = 1U << 4,
  LockCenterOffset = 1U << 5,
  LockFailsafeMode = 1U << 6,
  LockFailsafeValue = 1U << 7,
  LockStateCount = 1U << 8,
  LockStateNames = 1U << 9,
};

struct ChannelDefinition {
  uint8_t channelId; // stable 1..24
  uint8_t active;
  ChannelRole role;
  ChannelType type;
  int16_t constrainMin; // -500..0
  int16_t constrainMax; // 0..500
  int16_t centerOffset; // absolute shifted output-center in microseconds
  FailsafeMode failsafeMode;
  uint16_t failsafeValue;
  uint16_t otaLockedFields;
  uint8_t stateCount;
  uint16_t statePwm[20];
  char stateName[20][16];
};

struct ModelDefinition {
  uint8_t modelMac[6];
  char modelName[32];
  uint32_t revision;
  uint32_t fingerprint;
  uint16_t modelLockedFields;
  uint8_t modelDefinitionLocked;
  uint8_t ownerMac[6];
  uint8_t reserved;
  uint8_t reservedOwnerMac[6];
  ChannelDefinition channels[24];
};

struct ChannelProfile {
  char displayName[32];
  uint8_t inputSource;
  uint8_t invert;
  uint8_t curveType;
  uint8_t curveGain;
  int16_t trim;
  uint8_t dampingForward;
  uint8_t dampingReturn;
  uint8_t deadband;
  uint8_t behaviour;
};

struct SenderProfile {
  uint8_t modelMac[6];
  uint32_t profileRevision;
  char displayName[32];
  ChannelProfile channels[24];
};

bool validateModelDefinition(const ModelDefinition &definition);
bool validateSenderProfile(const SenderProfile &profile);
bool isModelChangeCompatible(const ModelDefinition &oldDefinition,
                             const ModelDefinition &newDefinition);
uint32_t calculateModelFingerprint(const ModelDefinition &definition);
void seedModelDefinitionFromFixedMapping(ModelDefinition *definition,
                                         const uint8_t stationMac[6]);
uint16_t clampModelPwm(int32_t pwm);

} // namespace remotify

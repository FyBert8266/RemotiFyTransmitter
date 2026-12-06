#include "RemotiFyStorage.h"
#include <Arduino.h>
#include <LittleFS.h>
#include <memory>
#include <new>
#include <stdio.h>
#include <string.h>

namespace remotify {
namespace {

static constexpr uint32_t kStorageMagic = 0x31524652U;
static constexpr uint16_t kStorageVersion = 1U;
static constexpr size_t kStorageHeaderSize = 12U;
static bool ensureFilesystem() {
  return LittleFS.begin(false, "/littlefs", 10, "littlefs");
}

static void buildModelPath(const uint8_t mac[6], char *path, size_t capacity) {
  snprintf(path, capacity,
           "/rf_model_%02X%02X%02X%02X%02X%02X.bin",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

} // namespace

bool loadStoredModelDefinition(const uint8_t modelMac[6],
                               ModelDefinition *definition) {
  if (!modelMac || !definition || !ensureFilesystem()) return false;
  char path[40];
  buildModelPath(modelMac, path, sizeof(path));
  File file = LittleFS.open(path, "r");
  if (!file) return false;
  if (file.size() < kStorageHeaderSize) {
    file.close();
    return false;
  }
  uint8_t header[kStorageHeaderSize] = {0};
  if (file.read(header, sizeof(header)) != sizeof(header)) {
    file.close();
    return false;
  }
  const uint32_t magic = getU32le(header);
  const uint16_t version = getU16le(header + 4);
  const uint16_t length = getU16le(header + 6);
  const uint32_t expectedCrc = getU32le(header + 8);
  if (magic != kStorageMagic || version != kStorageVersion ||
      length == 0 || length > kMaximumModelSize ||
      file.size() != kStorageHeaderSize + length) {
    file.close();
    return false;
  }
  std::unique_ptr<uint8_t[]> modelBuffer(new (std::nothrow) uint8_t[length]);
  if (!modelBuffer || file.read(modelBuffer.get(), length) != length) {
    file.close();
    return false;
  }
  file.close();
  if (crc32(modelBuffer.get(), length) != expectedCrc ||
      !decodeModelDefinition(modelBuffer.get(), length, definition) ||
      memcmp(definition->modelMac, modelMac, kMacSize) != 0) {
    return false;
  }
  return true;
}

bool saveStoredModelDefinition(const ModelDefinition &definition) {
  if (!validateModelDefinition(definition) ||
      calculateModelFingerprint(definition) != definition.fingerprint ||
      !ensureFilesystem()) return false;
  std::unique_ptr<uint8_t[]> modelBuffer(
      new (std::nothrow) uint8_t[kMaximumModelSize]);
  if (!modelBuffer) return false;
  size_t encodedLength = 0;
  if (!encodeModelDefinition(modelBuffer.get(), kMaximumModelSize,
                             &encodedLength, definition) ||
      encodedLength > UINT16_MAX) {
    return false;
  }
  uint8_t header[kStorageHeaderSize] = {0};
  putU32le(header, kStorageMagic);
  putU16le(header + 4, kStorageVersion);
  putU16le(header + 6, static_cast<uint16_t>(encodedLength));
  putU32le(header + 8, crc32(modelBuffer.get(), encodedLength));

  char path[40];
  char temporaryPath[44];
  buildModelPath(definition.modelMac, path, sizeof(path));
  snprintf(temporaryPath, sizeof(temporaryPath), "%s.tmp", path);
  File file = LittleFS.open(temporaryPath, "w");
  if (!file) return false;
  const size_t headerWritten = file.write(header, sizeof(header));
  const size_t bodyWritten = file.write(modelBuffer.get(), encodedLength);
  file.flush();
  file.close();
  if (headerWritten != sizeof(header) || bodyWritten != encodedLength) {
    LittleFS.remove(temporaryPath);
    return false;
  }
  LittleFS.remove(path);
  if (!LittleFS.rename(temporaryPath, path)) {
    LittleFS.remove(temporaryPath);
    return false;
  }
  return true;
}

} // namespace remotify

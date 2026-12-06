#pragma once

#include <stdint.h>
#include "RemotiFyModel.h"

namespace remotify {

bool loadStoredModelDefinition(const uint8_t modelMac[6],
                               ModelDefinition *definition);
bool saveStoredModelDefinition(const ModelDefinition &definition);

} // namespace remotify

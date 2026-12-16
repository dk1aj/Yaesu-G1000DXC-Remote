#pragma once

#include <stddef.h>
#include <stdint.h>

namespace geographic_azimuth {
bool shortPath(const uint8_t* deGrid, size_t deSize, const uint8_t* dxGrid, size_t dxSize,
               double& degrees);
}

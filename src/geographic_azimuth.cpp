#include "geographic_azimuth.h"

#include <cmath>

namespace {
constexpr double kRadiansPerDegree = 0.017453292519943295;

struct Coordinates {
  double lat;
  double lon;
};

int digit(uint8_t value, uint8_t first, int count) {
  if (value >= 'a' && value <= 'z') {
    value -= 'a' - 'A';
  }
  const int index = value - first;
  return index >= 0 && index < count ? index : -1;
}

bool locatorCenter(const uint8_t* locator, size_t size, Coordinates& center) {
  if (!locator || (size != 2 && size != 4 && size != 6 && size != 8)) {
    return false;
  }
  constexpr int divisions[] = {18, 10, 24, 10};
  constexpr uint8_t first[] = {'A', '0', 'A', '0'};
  double lon = -180.0;
  double lat = -90.0;
  double width = 360.0;
  double height = 180.0;
  for (size_t pair = 0; pair < size / 2; ++pair) {
    const int east = digit(locator[2 * pair], first[pair], divisions[pair]);
    const int north = digit(locator[2 * pair + 1], first[pair], divisions[pair]);
    if (east < 0 || north < 0) {
      return false;
    }
    width /= divisions[pair];
    height /= divisions[pair];
    lon += east * width;
    lat += north * height;
  }
  center = {lat + height / 2.0, lon + width / 2.0};
  return true;
}
}

bool geographic_azimuth::shortPath(const uint8_t* deGrid, size_t deSize,
                                   const uint8_t* dxGrid, size_t dxSize, double& degrees) {
  Coordinates from, to;
  if (!locatorCenter(deGrid, deSize, from) || !locatorCenter(dxGrid, dxSize, to)) {
    return false;
  }

  const double startLat = from.lat * kRadiansPerDegree;
  const double endLat = to.lat * kRadiansPerDegree;
  const double deltaLon = (to.lon - from.lon) * kRadiansPerDegree;
  const double east = std::sin(deltaLon) * std::cos(endLat);
  const double north = std::cos(startLat) * std::sin(endLat) -
                       std::sin(startLat) * std::cos(endLat) * std::cos(deltaLon);
  // Coincident or antipodal centers have no unique initial bearing.
  constexpr double kUndefinedTolerance = 1e-12;
  if (std::abs(east) < kUndefinedTolerance && std::abs(north) < kUndefinedTolerance) {
    return false;
  }

  const double angle = std::atan2(east, north) / kRadiansPerDegree;
  degrees = std::fmod(angle + 360.0, 360.0);
  return true;
}

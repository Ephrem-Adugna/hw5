#pragma once

#include <vector>

#include "mothership.h"

class SeafloorSurvey
{
public:
  explicit SeafloorSurvey(int robot_count);
  void recordDebris(Location location);
  int getSignalStrength(Location location) const;

private:
  std::vector<std::vector<int>> debris_by_robot;
};

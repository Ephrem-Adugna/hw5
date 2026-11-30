#include "seafloor_survey.h"

#include <algorithm>

SeafloorSurvey::SeafloorSurvey(int robot_count)
    : debris_by_robot(robot_count)
{
}

void SeafloorSurvey::recordDebris(Location location)
{
  std::vector<int> &segments = debris_by_robot[location.robot];
  if (segments.empty() || segments.back() != location.segment)
  {
    segments.push_back(location.segment);
  }
}

int SeafloorSurvey::getSignalStrength(Location location) const
{
  const int robot_count = static_cast<int>(debris_by_robot.size());
  const int neighboring_robots[] = {
      (location.robot + robot_count - 1) % robot_count,
      location.robot,
      (location.robot + 1) % robot_count};
  const int first_segment = location.segment - SIGNAL_RANGE;
  const int last_segment = location.segment + SIGNAL_RANGE;
  int signal = 0;

  for (int index = 0; index < 3; ++index)
  {
    const int robot = neighboring_robots[index];
    if ((index > 0 && robot == neighboring_robots[index - 1]) ||
        (index > 1 && robot == neighboring_robots[0]))
    {
      continue;
    }

    const std::vector<int> &segments = debris_by_robot[robot];
    const auto first = std::lower_bound(segments.begin(), segments.end(), first_segment);
    const auto last = std::upper_bound(segments.begin(), segments.end(), last_segment);
    signal += static_cast<int>(last - first);
  }

  return signal;
}

#include "search.h"

#include <algorithm>
#include <queue>
#include <vector>

namespace
{
  struct RobotCandidate
  {
    int signal;
    int position;
    int robot;
    int version;
  };

  struct CandidateOrder
  {
    bool operator()(const RobotCandidate &left, const RobotCandidate &right) const
    {
      if (left.signal != right.signal)
      {
        return left.signal < right.signal;
      }
      if (left.position != right.position)
      {
        return left.position > right.position;
      }
      return left.robot > right.robot;
    }
  };
}

Search::Search(Mothership &mothership)
    : mothership(mothership), survey(mothership.getRobotCount())
{
}

SearchResult Search::findShipwreck()
{
  const int robot_count = mothership.getRobotCount();
  if (robot_count == 0)
  {
    return SearchResult{false, Location{}};
  }

  const std::vector<Location> &abysses = mothership.getAbysses();
  std::vector<int> last_segment(robot_count, TETHER_LENGTH);

  for (const Location &abyss : abysses)
  {
    last_segment[abyss.robot] = std::min(TETHER_LENGTH, abyss.segment - 1);
  }

  std::vector<int> signal_by_robot(robot_count, 0);
  std::vector<int> version_by_robot(robot_count, 0);
  std::vector<bool> finished(robot_count, false);
  std::priority_queue<RobotCandidate, std::vector<RobotCandidate>, CandidateOrder> candidates;

  for (int robot = 0; robot < robot_count; ++robot)
  {
    candidates.push({0, 0, robot, 0});
  }

  while (!candidates.empty())
  {
    const RobotCandidate candidate = candidates.top();
    candidates.pop();

    if (finished[candidate.robot] ||
        candidate.version != version_by_robot[candidate.robot] ||
        candidate.signal != signal_by_robot[candidate.robot] ||
        candidate.position != mothership.getRobotPosition(candidate.robot))
    {
      continue;
    }

    const int robot = candidate.robot;
    const int position = mothership.getRobotPosition(robot);
    if (position >= last_segment[robot])
    {
      finished[robot] = true;
      continue;
    }

    mothership.switchToRobot(robot);
    const int chunk_end =
        std::min(last_segment[robot], position + 1'000);
    while (mothership.getRobotPosition(robot) < chunk_end)
    {
      const int safe_distance =
          chunk_end - mothership.getRobotPosition(robot);
      const DriveResult result = mothership.driveActiveRobot(
          std::min(MAX_SEGMENTS_PER_DRIVE, safe_distance));

      if (result.reason == DriveStopReason::ShipwreckFound)
      {
        return SearchResult{true, Location{robot, mothership.getRobotPosition(robot)}};
      }

      if (result.reason == DriveStopReason::DebrisFound)
      {
        const int segment = mothership.getRobotPosition(robot);
        survey.recordDebris({robot, segment});

        const int neighboring_robots[] = {
            (robot + robot_count - 1) % robot_count,
            robot,
            (robot + 1) % robot_count};
        for (int index = 0; index < 3; ++index)
        {
          const int nearby_robot = neighboring_robots[index];
          if (finished[nearby_robot] ||
              (index > 0 && nearby_robot == neighboring_robots[index - 1]) ||
              (index > 1 && nearby_robot == neighboring_robots[0]))
          {
            continue;
          }

          const int nearby_position = mothership.getRobotPosition(nearby_robot);
          const int signal =
              survey.getSignalStrength({nearby_robot, nearby_position});
          if (signal != signal_by_robot[nearby_robot])
          {
            signal_by_robot[nearby_robot] = signal;
            ++version_by_robot[nearby_robot];
            candidates.push({signal, nearby_position, nearby_robot,
                             version_by_robot[nearby_robot]});
          }
        }
      }
    }

    const int updated_position = mothership.getRobotPosition(robot);
    if (updated_position >= last_segment[robot])
    {
      finished[robot] = true;
      continue;
    }

    signal_by_robot[robot] =
        survey.getSignalStrength({robot, updated_position});
    ++version_by_robot[robot];
    candidates.push({signal_by_robot[robot], updated_position, robot,
                     version_by_robot[robot]});
  }

  return SearchResult{false, Location{}};
}

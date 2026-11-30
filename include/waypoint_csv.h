#pragma once

#include "aubo_plugin.h"

#include <string>
#include <vector>

namespace openmind::locomotion
{
using WaypointGroup = std::vector<LocWaypoint>;

// Preserves each execution_index/execution_total group as one MoveX request.
// A legacy elapsed_ms column is accepted and ignored.
std::vector<WaypointGroup> LoadWaypointGroups(const std::string& path);

} // namespace openmind::locomotion

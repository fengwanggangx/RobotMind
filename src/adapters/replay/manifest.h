#pragma once
#include <robotmind/adapters/replay.h>

namespace robotmind::replay
{
	std::vector<execution::RgbdFrame> loadRecording(const Config& cfg);
}

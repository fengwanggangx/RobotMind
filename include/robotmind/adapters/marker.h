#pragma once
#include <robotmind/ports/frame.h>

namespace robotmind::vision
{
	inline constexpr char version[] = "grid6-kabsch-1";

	struct Detection
	{
		std::optional<world::Pose> m_pose;
		std::string m_missing;
	};

	Detection detect(const execution::RgbdFrame& frame);
}

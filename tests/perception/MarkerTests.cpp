#include "probe.h"
#include <iomanip>
#include <iostream>
#include <robotmind/adapters/marker.h>

int main(int argc, char** argv)
{
	using namespace robotmind;
	using namespace execution;
	if (2 != argc)
	{
		return 2;
	}
	try
	{
		probe::Bindings ids;
		replay::FileCapture camera(ids.m_camera, ids.m_vision, { argv[1], "camera_front", 1, 0 });
		uint64_t now = 0;
		std::cout << std::setprecision(17);
		for (size_t i = 0; i < camera.size(); ++i)
		{
			Command cmd = ids.capture(2 * i + 1, now);
			if (!camera.start(cmd).ok())
			{
				return 1;
			}
			now = camera.wake();
			Reply reply = camera.finish(cmd, now);
			if ("SUCCEEDED" != reply.m_state)
			{
				return 1;
			}
			Result<RgbdFrame> frame = camera.consume(ids.m_camera, ids.observe(reply), now);
			if (!frame.ok())
			{
				return 1;
			}
			vision::Detection result = vision::detect(frame.value());
			if (!result.m_pose.has_value())
			{
				std::cout << result.m_missing << "\n";
				continue;
			}
			const world::Pose& pose = *result.m_pose;
			std::cout << pose.m_frame << " " << pose.m_calibration;
			for (double value : pose.m_xyz)
			{
				std::cout << " " << value;
			}
			for (double value : pose.m_rotation)
			{
				std::cout << " " << value;
			}
			std::cout << "\n";
		}
		return 0;
	}
	catch (const Error& err)
	{
		std::cerr << err.m_code << " " << err.m_path << "\n";
		return 1;
	}
}

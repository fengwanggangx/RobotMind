#include "probe.h"
#include <iostream>
#include <robotmind/common/numeric.h>

int main(int argc, char** argv)
{
	using namespace robotmind;
	using namespace execution;
	uint64_t now = 0;
	if ((2 != argc && 3 != argc && 5 != argc && 6 != argc) || (argc >= 3 && !utility::to_number(argv[2], now)))
	{
		std::cerr << "FrameReplay manifest.json [start_ms [reject|drop|disconnect|corrupt|delay sequence [delay_ms]]]\n";
		return 2;
	}
	try
	{
		probe::Bindings bindings;
		replay::Config cfg{ argv[1], "camera_front", 1, now };
		if (argc >= 5)
		{
			using replay::Fault;
			const std::map<std::string, Fault> faults{ { "reject", Fault::Reject }, { "drop", Fault::Drop }, { "disconnect", Fault::Disconnect }, { "corrupt", Fault::Corrupt }, { "delay", Fault::Delay } };
			const auto vIter = faults.find(argv[3]);
			uint64_t sequence = 0, delay = 0;
			if (faults.end() == vIter || !utility::to_number(argv[4], sequence) || (Fault::Delay == vIter->second) != (6 == argc) || (6 == argc && !utility::to_number(argv[5], delay)))
			{
				throw Error("INVALID_CONFIG", "Invalid fault arguments", "injection");
			}
			cfg.m_injection.emplace(sequence, vIter->second, delay);
		}
		replay::FileCapture camera(bindings.m_camera, bindings.m_vision, cfg);
		for (size_t index = 0; index < camera.size(); ++index)
		{
			Command cmd = bindings.capture(index * 2 + 1, now);
			Result<Unit> accepted = camera.start(cmd);
			if (!accepted.ok())
			{
				throw accepted.error();
			}
			now = camera.wake();
			Reply reply = camera.finish(cmd, now);
			if ("SUCCEEDED" != reply.m_state)
			{
				throw camera.error().value();
			}
			Result<RgbdFrame> result = camera.consume(bindings.m_camera, bindings.observe(reply), now);
			if (!result.ok())
			{
				throw result.error();
			}
			const RgbdFrame& frame = result.value();
			std::cout << "{\"command\":" << cmd.m_identity.m_id << ",\"sequence\":" << frame.m_sequence << ",\"sample_ms\":" << frame.m_sample << ",\"receive_ms\":" << frame.m_received << ",\"reply_ms\":" << reply.m_sample
			          << ",\"color_sha256\":\"" << frame.m_color_sha256 << "\",\"depth_sha256\":\"" << frame.m_depth_sha256 << "\",\"calibration_sha256\":\"" << frame.m_calibration->m_sha256 << "\"}\n";
		}
		return 0;
	}
	catch (const Error& err)
	{
		std::cerr << err.m_code << " " << err.m_path << " " << err.m_message << "\n";
		return 1;
	}
}

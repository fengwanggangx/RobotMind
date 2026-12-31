#pragma once
#include <robotmind/adapters/marker.h>
#include <robotmind/ports/perception.h>

namespace robotmind::vision
{
	struct Trace
	{
		uint64_t m_capture{}, m_observe{}, m_sequence{}, m_sample{}, m_received{}, m_revision{};
		std::string m_color, m_depth, m_calibration, m_reason;
	};

	class Observe final : public execution::PerceptionEndpoint
	{
		execution::FrameReader& m_camera;
		InstanceHandle m_capture;
		world::WorldScope m_world;
		std::string m_source;
		uint64_t m_ttl;
		std::optional<execution::RgbdFrame> m_frame;
		std::optional<execution::Command> m_command;
		std::vector<Trace> m_history;

	public:
		Observe(const InstanceHandle& vision, const InstanceHandle& camera, execution::FrameReader& reader, const world::WorldScope& scope, const std::string& source, uint64_t ttl);

		void reset() override;
		const std::vector<Trace>& history() const;
		Result<Unit> start(const execution::Command& cmd) override;
		execution::Reply finish(const execution::Command& cmd, uint64_t now) override;
	};
}

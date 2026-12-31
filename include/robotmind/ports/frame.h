#pragma once
#include <robotmind/ports/command.h>

namespace robotmind::execution
{
	struct Calibration
	{
		uint64_t m_revision{};
		std::string m_camera, m_sha256;
		size_t m_width{}, m_height{};
		double m_fx{}, m_fy{}, m_cx{}, m_cy{}, m_depth_scale{}, m_marker_side{};
		world::Pose m_table_from_camera, m_marker_from_object;
		std::vector<std::string> m_marker;
	};

	struct RgbdFrame
	{
		Identity m_capture;
		uint64_t m_sequence{}, m_sample{}, m_received{};
		std::string m_color_sha256, m_depth_sha256;
		std::shared_ptr<const Calibration> m_calibration;
		std::vector<uint8_t> m_rgb;
		std::vector<uint16_t> m_depth;
	};

	class FrameReader
	{
	public:
		virtual ~FrameReader() = default;
		virtual Result<RgbdFrame> consume(const InstanceHandle& camera, const Command& observe, uint64_t now) = 0;
	};
}

#pragma once
#include <filesystem>
#include <robotmind/ports/frame.h>
#include <robotmind/ports/perception.h>

namespace robotmind::replay
{
	enum class Fault
	{
		Reject,
		Delay,
		Drop,
		Disconnect,
		Corrupt
	};

	struct Injection
	{
		uint64_t m_sequence;
		Fault m_fault;
		uint64_t m_delay{};
	};

	struct Config
	{
		std::filesystem::path m_manifest;
		std::string m_camera;
		uint64_t m_calibration{}, m_start{}, m_ttl{ 600 };
		std::optional<Injection> m_injection;
	};

	// The recording is validated before activation. No file I/O runs on the virtual clock.
	class FileCapture final : public execution::PerceptionEndpoint, public execution::FrameReader
	{
		struct Slot
		{
			execution::RgbdFrame m_frame;
			PropertyValue m_reference;
			std::string m_object;
			uint64_t m_authority{}, m_replied{};
		};

		InstanceHandle m_vision;
		std::vector<execution::RgbdFrame> m_recording;
		std::optional<Injection> m_injection;
		std::optional<execution::Command> m_pending;
		std::optional<Slot> m_ready;
		std::optional<Error> m_error;
		size_t m_next{};
		uint64_t m_clock{}, m_ttl{}, m_due{ UINT64_MAX }, m_last_id{};
		bool m_revoked{};

		bool injected(Fault fault, uint64_t sequence) const;
		execution::Reply failed(const execution::Command& cmd, uint64_t now, const std::string& code);

	public:
		FileCapture(const FileCapture& arg) = delete;
		FileCapture& operator=(const FileCapture& arg) = delete;
		FileCapture(const InstanceHandle& camera, const InstanceHandle& vision, const Config& cfg);

		size_t size() const;
		uint64_t wake() const;
		const std::optional<Error>& error() const;

		void revoke();
		void reset() override;
		Result<Unit> advance(uint64_t now);
		Result<Unit> start(const execution::Command& cmd) override;
		execution::Reply finish(const execution::Command& cmd, uint64_t now) override;
		Result<execution::RgbdFrame> consume(const InstanceHandle& camera, const execution::Command& observe, uint64_t now) override;
	};
}

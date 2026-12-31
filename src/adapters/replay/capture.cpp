#include "manifest.h"
#include <algorithm>

namespace robotmind::replay
{
	using execution::Command;
	using execution::Identity;
	using execution::Reply;
	using execution::RgbdFrame;

	namespace
	{
		bool valid(const InstanceHandle& handle)
		{
			const RegistryScope& scope = handle.m_scope;
			const InstanceKey& key = handle.m_key;
			return 0 != scope.m_session && !scope.m_body_id.m_value.empty() && 0 != scope.m_epoch && scope.m_epoch <= INT64_MAX && scope.m_body_id == key.m_body_id && scope.m_epoch == key.m_epoch && !key.m_provider_id.empty() && !key.m_export_id.empty() && 0 != key.m_generation;
		}

		const CapabilityDefinition& contract(const std::string& name)
		{
			static const std::vector<CapabilityDefinition> definitions = standardDefinitions();
			const auto vIter = std::find_if(definitions.begin(), definitions.end(), [&](const CapabilityDefinition& definition)
			{
				return name == definition.getKey().m_name;
			});
			if (definitions.end() == vIter)
			{
				throw Error("MISSING_CONTRACT", name);
			}
			return *vIter;
		}
	}

	FileCapture::FileCapture(const InstanceHandle& camera, const InstanceHandle& vision, const Config& cfg) : PerceptionEndpoint(camera, { "camera.capture" }), m_vision(vision), m_injection(cfg.m_injection), m_clock(cfg.m_start), m_ttl(cfg.m_ttl)
	{
		if (!valid(camera) || !valid(vision) || camera.m_scope != vision.m_scope || camera == vision)
		{
			throw Error("ENDPOINT_MISMATCH", "Invalid replay binding");
		}
		if (0 == m_ttl || m_ttl > 600)
		{
			throw Error("INVALID_CONFIG", "Expected 1..600 ms", "ttl_ms");
		}
		m_recording = loadRecording(cfg);
		if (m_injection.has_value())
		{
			const Injection& fault = *m_injection;
			const auto vIter = std::find_if(m_recording.begin(), m_recording.end(), [&](const RgbdFrame& frame)
			{
				return frame.m_sequence == fault.m_sequence;
			});
			if (m_recording.end() == vIter || (Fault::Delay == fault.m_fault) != (0 != fault.m_delay) || fault.m_delay > INT64_MAX - vIter->m_received)
			{
				throw Error("INVALID_CONFIG", "Invalid replay fault", "injection");
			}
		}
	}

	bool FileCapture::injected(Fault fault, uint64_t sequence) const
	{
		return m_injection.has_value() && fault == m_injection->m_fault && sequence == m_injection->m_sequence;
	}

	size_t FileCapture::size() const
	{
		return m_recording.size();
	}

	uint64_t FileCapture::wake() const
	{
		return m_due;
	}

	const std::optional<Error>& FileCapture::error() const
	{
		return m_error;
	}

	void FileCapture::reset()
	{
		if (m_pending.has_value())
		{
			m_recording[m_next - 1] = {};
			m_pending.reset();
		}
		m_ready.reset();
		m_due = UINT64_MAX;
	}

	void FileCapture::revoke()
	{
		reset();
		m_revoked = true;
		m_recording.clear();
	}

	Result<Unit> FileCapture::advance(uint64_t now)
	{
		if (m_revoked)
		{
			return Error("REVOKED", "Capture instance withdrawn");
		}
		if (now < m_clock || now > INT64_MAX)
		{
			reset();
			return Error("CLOCK_ERROR", "Invalid replay time");
		}
		m_clock = now;
		if (m_pending.has_value() && now >= m_pending->m_deadline)
		{
			reset();
			return Error("CAPTURE_TIMEOUT", "Capture deadline reached");
		}
		if (m_ready.has_value() && now >= m_due)
		{
			reset();
			return Error("FRAME_EXPIRED", "Exposure expired");
		}
		return Unit{};
	}

	Result<Unit> FileCapture::start(const Command& cmd)
	{
		const Identity& id = cmd.m_identity;
		if (instance() != id.m_endpoint || operation() != cmd.m_operation || "capture" != id.m_role || cmd.m_effect.has_value() || 0 == cmd.m_authority || id.m_task.empty() || id.m_step.empty() || cmd.m_object.empty() || 0 == id.m_attempt)
		{
			return Error("ENDPOINT_MISMATCH", "Invalid capture binding");
		}
		if (id.m_id <= m_last_id || cmd.m_at >= cmd.m_deadline || cmd.m_deadline > INT64_MAX || !contract("camera.capture").validateInput(cmd.m_args).ok())
		{
			return Error("INVALID_ARGUMENT", "Invalid capture request or repeated command");
		}
		Result<Unit> tick = advance(cmd.m_at);
		if (!tick.ok())
		{
			return tick.error();
		}
		if (m_pending.has_value() || m_ready.has_value())
		{
			return Error("BUSY", "Previous exposure still owned");
		}
		if (m_next == m_recording.size())
		{
			return Error("END_OF_RECORDING", "No more frames");
		}
		m_error.reset();
		m_last_id = id.m_id;
		RgbdFrame& frame = m_recording[m_next++];
		uint64_t seq = frame.m_sequence;
		if (injected(Fault::Reject, seq))
		{
			frame = {};
			return Error("LOCAL_REJECTION", "Injected capture rejection");
		}
		if (injected(Fault::Delay, seq))
		{
			frame.m_received += m_injection->m_delay;
		}
		m_pending = cmd;
		m_due = injected(Fault::Drop, seq) ? cmd.m_deadline : std::min(cmd.m_deadline, std::max(cmd.m_at, frame.m_received));
		return Unit{};
	}

	Reply FileCapture::failed(const Command& cmd, uint64_t now, const std::string& code)
	{
		m_error.emplace(code, "Replay capture failed", "camera.capture");
		return { cmd.m_identity, 3, now, "FAILED", "NONE", true };
	}

	Reply FileCapture::finish(const Command& cmd, uint64_t now)
	{
		if (!m_pending.has_value() || cmd != *m_pending)
		{
			return failed(cmd, now, "STALE_COMMAND");
		}
		m_error.reset();
		Result<Unit> tick = advance(now);
		if (!tick.ok())
		{
			return failed(cmd, now, tick.error().m_code);
		}
		if (now < m_due)
		{
			return { cmd.m_identity, 1, now, "RUNNING", "NONE" };
		}
		RgbdFrame& frame = m_recording[m_next - 1];
		if (injected(Fault::Disconnect, frame.m_sequence))
		{
			revoke();
			return failed(cmd, now, "DEVICE_LOST");
		}
		if (injected(Fault::Corrupt, frame.m_sequence))
		{
			reset();
			return failed(cmd, now, "INVALID_PAYLOAD");
		}
		if (frame.m_sample > now || now - frame.m_sample >= m_ttl)
		{
			reset();
			return failed(cmd, now, "INVALID_FRAME");
		}
		const Identity& id = cmd.m_identity;
		const RegistryScope& scope = instance().m_scope;
		Slot& slot = m_ready.emplace();
		slot.m_object = cmd.m_object;
		slot.m_authority = cmd.m_authority;
		slot.m_replied = now;
		slot.m_reference.m_value = _TyValues{
			{ "frame_id", { std::to_string(id.m_id) } },
			{ "sample_time_ms", { static_cast<int64_t>(frame.m_sample) } },
			{ "calibration_revision", { std::to_string(frame.m_calibration->m_revision) } },
			{ "source", { frame.m_calibration->m_camera } },
			{ "format", { std::string("rgbd") } },
			{ "body_id", { scope.m_body_id.m_value } },
			{ "epoch", { static_cast<int64_t>(scope.m_epoch) } }
		};
		m_due = frame.m_sample + m_ttl;
		frame.m_capture = id;
		slot.m_frame = std::move(frame);
		m_pending.reset();
		Reply reply{ id, 3, now, "SUCCEEDED", "NONE", true };
		reply.m_output.emplace_back("frame", slot.m_reference, "");
		return reply;
	}

	Result<RgbdFrame> FileCapture::consume(const InstanceHandle& camera, const Command& observe, uint64_t now)
	{
		const Identity& id = observe.m_identity;
		if (instance() != camera || m_vision != id.m_endpoint || "observe" != id.m_role || DefinitionKey{ "scene.observe" } != observe.m_operation || observe.m_effect.has_value())
		{
			return Error("ENDPOINT_MISMATCH", "Wrong camera or recognizer");
		}
		Result<Unit> tick = advance(now);
		if (!tick.ok())
		{
			return tick.error();
		}
		if (!m_ready.has_value())
		{
			return Error("STALE_FRAME", "No unconsumed exposure");
		}
		Slot& slot = *m_ready;
		const Identity& owner = slot.m_frame.m_capture;
		if (owner.m_endpoint != camera || id.m_id <= owner.m_id || id.m_task != owner.m_task || id.m_step != owner.m_step || id.m_attempt != owner.m_attempt || observe.m_object != slot.m_object || observe.m_authority != slot.m_authority)
		{
			return Error("FRAME_MISMATCH", "Wrong frame owner");
		}
		Result<_TyValues> input = contract("scene.observe").validateInput(observe.m_args);
		if (!input.ok() || input.value().at("frame") != slot.m_reference || std::get<std::string>(input.value().at("object_id").m_value) != slot.m_object || observe.m_at < slot.m_replied || observe.m_at > now)
		{
			return Error("FRAME_MISMATCH", "Invalid frame reference or time");
		}
		m_last_id = id.m_id;
		if (now >= observe.m_deadline)
		{
			reset();
			return Error("OBSERVE_TIMEOUT", "Observation deadline reached");
		}
		RgbdFrame result = std::move(slot.m_frame);
		reset();
		return result;
	}
}

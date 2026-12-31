#include <robotmind/adapters/observe.h>
#include <robotmind/ports/reasons.h>

namespace robotmind::vision
{
	using namespace execution;
	using namespace world;

	Observe::Observe(const InstanceHandle& vision, const InstanceHandle& camera, FrameReader& reader, const WorldScope& scope, const std::string& source, uint64_t ttl) : PerceptionEndpoint(vision, { "scene.observe" }), m_camera(reader), m_capture(camera), m_world(scope), m_source(source), m_ttl(ttl)
	{
		const RegistryScope& binding = vision.m_scope;
		if (camera.m_scope != binding || scope.m_session != binding.m_session || scope.m_epoch != binding.m_epoch || scope.m_body != binding.m_body_id.m_value || scope.m_config != binding.m_config || source.empty() || 0 == ttl)
		{
			throw Error("ENDPOINT_MISMATCH", "Invalid observation source");
		}
	}

	void Observe::reset()
	{
		m_command.reset();
		m_frame.reset();
	}

	const std::vector<Trace>& Observe::history() const
	{
		return m_history;
	}

	Result<Unit> Observe::start(const Command& cmd)
	{
		if (m_command.has_value())
		{
			return Error("BUSY", "Observation in progress");
		}
		if (instance() != cmd.m_identity.m_endpoint || operation() != cmd.m_operation || "observe" != cmd.m_identity.m_role || cmd.m_effect.has_value() || cmd.m_at >= cmd.m_deadline || 3 != cmd.m_args.size())
		{
			return Error("ENDPOINT_MISMATCH", "Wrong observation command");
		}
		const auto vIter = std::find_if(cmd.m_args.begin(), cmd.m_args.end(), [](const Argument& item)
		{
			return "predicates" == item.m_name;
		});
		const PropertyValue::_TyArray* channels = cmd.m_args.end() == vIter ? nullptr : std::get_if<PropertyValue::_TyArray>(&vIter->m_value.m_value);
		_TyNames names;
		if (nullptr != channels)
		{
			for (const auto& item : *channels)
			{
				const std::string* name = std::get_if<std::string>(&item.m_value);
				if (nullptr != name)
				{
					names.insert(*name);
				}
			}
		}
		if (nullptr == channels || 2 != channels->size() || _TyNames{ "identity", "pose" } != names)
		{
			return Error("INVALID_ARGUMENT", "Expected identity and pose");
		}
		Result<RgbdFrame> frame = m_camera.consume(m_capture, cmd, cmd.m_at);
		if (!frame.ok())
		{
			return frame.error();
		}
		m_frame.emplace(std::move(frame).value());
		m_command = cmd;
		return Unit{};
	}

	Reply Observe::finish(const Command& cmd, uint64_t now)
	{
		Reply reply{ cmd.m_identity, 3, now, "FAILED", "NONE", true };
		if (!m_command.has_value() || *m_command != cmd)
		{
			return reply;
		}
		RgbdFrame frame = std::move(*m_frame);
		reset();
		if (now < cmd.m_at || now >= cmd.m_deadline)
		{
			return reply;
		}
		Detection candidate;
		try
		{
			candidate = detect(frame);
		}
		catch (const Error&)
		{
			return reply;
		}
		const Calibration& calibration = *frame.m_calibration;
		m_history.push_back({ frame.m_capture.m_id, cmd.m_identity.m_id, frame.m_sequence, frame.m_sample, frame.m_received, calibration.m_revision, std::move(frame.m_color_sha256), std::move(frame.m_depth_sha256), calibration.m_sha256, candidate.m_missing });
		ObservationBatch& batch = reply.m_batch.emplace();
		batch.m_scope = m_world;
		batch.m_seq = frame.m_sequence;
		batch.m_sample = frame.m_sample;
		batch.m_ttl = m_ttl;
		batch.m_round = Round{ m_source, cmd.m_object, frame.m_capture.m_id };
		if (candidate.m_pose.has_value())
		{
			batch.m_items = { { { "identity" }, true }, { { "pose" }, *candidate.m_pose } };
		}
		else
		{
			batch.m_items = { { { "identity" }, {}, "", candidate.m_missing }, { { "pose" }, {}, "", candidate.m_missing } };
		}
		reply.m_output = { { "observations", observations(batch, cmd.m_object, m_source), "" }, { "unknown_reasons", unknownReasons(batch), "" } };
		reply.m_state = "SUCCEEDED";
		return reply;
	}
}

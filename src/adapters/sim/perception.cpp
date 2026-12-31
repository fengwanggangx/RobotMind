#include <robotmind/adapters/sim_perception.h>

namespace robotmind::simulation
{
	using execution::Command;
	using execution::Identity;
	using execution::observations;
	using execution::PerceptionEndpoint;
	using execution::Reply;

	class Perception::Capture final : public PerceptionEndpoint
	{
		Perception& m_scene;

	public:
		Capture(Perception& scene, const InstanceHandle& instance) : PerceptionEndpoint(instance, { "camera.capture" }), m_scene(scene)
		{
		}

		void reset() override
		{
			m_scene.m_frame.reset();
		}

		Result<Unit> start(const Command&) override
		{
			reset();
			return Unit{};
		}

		Reply finish(const Command& cmd, uint64_t now) override
		{
			const Identity& id = cmd.m_identity;
			const strategy::BindingProfile& profile = m_scene.m_profile;
			const RegistryScope& scope = id.m_endpoint.m_scope;
			const world::_TyNames& faults = m_scene.m_faults;
			Frame& frame = m_scene.m_frame.emplace();
			frame.m_owner = id;
			frame.m_batch = m_scene.m_source.capture(now);
			frame.m_reference.m_value = _TyValues{
				{ "frame_id", { std::to_string(id.m_id) } },
				{ "sample_time_ms", { static_cast<int64_t>(frame.m_batch.m_sample) } },
				{ "calibration_revision", { std::to_string(profile.m_calibration) } },
				{ "source", { container::with(faults, std::string("camera")) ? std::string("other") : profile.m_camera } },
				{ "format", { container::with(faults, std::string("format")) ? std::string("raw") : profile.m_format } },
				{ "body_id", { scope.m_body_id.m_value } },
				{ "epoch", { static_cast<int64_t>(scope.m_epoch + (container::with(faults, std::string("epoch")) ? 1 : 0)) } }
			};
			Reply ev{ id, 3, now, "SUCCEEDED", "NONE", true };
			ev.m_output.emplace_back("frame", frame.m_reference, "");
			return ev;
		}
	};

	class Perception::Observe final : public PerceptionEndpoint
	{
		Perception& m_scene;

	public:
		Observe(Perception& scene, const InstanceHandle& instance) : PerceptionEndpoint(instance, { "scene.observe" }), m_scene(scene)
		{
		}

		void reset() override
		{
			m_scene.m_frame.reset();
		}

		Result<Unit> start(const Command& cmd) override
		{
			if (!m_scene.m_frame.has_value())
			{
				return Error("LOCAL_REJECTION", "No captured frame");
			}
			const Frame& frame = *m_scene.m_frame;
			const Identity& owner = frame.m_owner;
			const Identity& id = cmd.m_identity;
			const auto vIter = std::find_if(cmd.m_args.begin(), cmd.m_args.end(), [](const Argument& item)
			{
				return "frame" == item.m_name;
			});
			if (id.m_endpoint.m_scope != owner.m_endpoint.m_scope || id.m_task != owner.m_task || id.m_step != owner.m_step || id.m_attempt != owner.m_attempt || cmd.m_args.end() == vIter || vIter->m_value != frame.m_reference)
			{
				reset();
				return Error("LOCAL_REJECTION", "Frame ownership mismatch");
			}
			return Unit{};
		}

		Reply finish(const Command& cmd, uint64_t now) override
		{
			Reply ev{ cmd.m_identity, 3, now, "SUCCEEDED", "NONE", true };
			ev.m_batch.emplace(std::move(m_scene.m_frame.value().m_batch));
			reset();
			ev.m_output = { { "observations", observations(*ev.m_batch, cmd.m_object, m_scene.m_profile.m_source), "" }, { "unknown_reasons", { PropertyValue::_TyArray{} }, "" } };
			return ev;
		}
	};

	Perception::Perception(FrameSource& source, const strategy::BindingProfile& profile, const world::_TyNames& faults) : m_source(source), m_profile(profile), m_faults(faults)
	{
	}

	std::unique_ptr<PerceptionEndpoint> Perception::bind(const InstanceHandle& instance, const DefinitionKey& operation)
	{
		if ("camera.capture" == operation.m_name)
		{
			return std::make_unique<Capture>(*this, instance);
		}
		if ("scene.observe" == operation.m_name)
		{
			return std::make_unique<Observe>(*this, instance);
		}
		return nullptr;
	}
}

#include "offline.h"
#include "fixture.h"
#include <robotmind/provider/declared.h>

namespace robotmind::offline
{
	using fixture::checked;
	using fixture::readFile;
	using world::input::require;

	namespace
	{
		AssemblyInput inputs()
		{
			AssemblyInput input;
			input.m_factory = declaredProvider;
			input.m_definitions = standardDefinitions();
			input.m_services.emplace("marker_vision", ServiceSnapshot{ { "vision.infer" }, true, 1, 0 });
			ProviderDescriptor& camera = input.m_types["file.rgbd"];
			camera.m_type = "file.rgbd";
			camera.m_version = "1.0.0";
			camera.m_devices["camera"].m_types.insert("camera.rgbd");
			ProviderDescriptor& vision = input.m_types["marker.grid6"];
			vision.m_type = "marker.grid6";
			vision.m_version = "1.0.0";
			vision.m_services.emplace("vision", DefinitionKey{ "vision.infer" });
			for (const auto& def : input.m_definitions)
			{
				const DefinitionKey& key = def.getKey();
				if ("camera.capture" == key.m_name)
				{
					camera.m_exports.push_back({ "capture", key, { "camera" }, {}, def.getResourceRoles() });
				}
				else if ("scene.observe" == key.m_name)
				{
					vision.m_exports.push_back({ "observe", key, { "vision" }, {}, def.getResourceRoles() });
				}
			}
			return input;
		}
	}

	StationD::StationD(const Options& options, const Config& cfg) : m_options(options)
	{
		BodyId id = checked(m_manager.loadBody("plan/V0.0.1/robot_d.json"));
		ProviderPlan plan = checked(loadProviderPlan("configs/perception/providers-d.json", id));
		checked(m_registry.activateAndAssemble(inputs(), plan, 0));
		ResolutionFrame initial = checked(m_registry.captureResolutionFrame(0));
		m_profile = checked(strategy::parseProfile(readFile("configs/binding-profiles.json"), initial));
		_TyQuery query = makeQuery(std::move(initial));
		const RegistryScope& scope = query->scope();
		std::map<std::string, InstanceHandle> instances;
		for (const auto& [key, entry] : query->entries())
		{
			const std::string& op = entry.m_definition.getKey().m_name;
			require(container::with(m_grant.m_operations, op) && instances.emplace(op, InstanceHandle{ scope, key }).second, "providers");
			for (const auto& [name, access] : entry.m_resources)
			{
				require(Access::Read == access, "resources");
				m_keys.insert(name);
			}
		}
		require(2 == instances.size(), "providers");
		const InstanceHandle& camera = instances.at("camera.capture");
		const InstanceHandle& vision = instances.at("scene.observe");
		m_config = checked(parseWorld(readFile("configs/perception/world-d.json")));
		require(m_config.m_object == m_grant.m_object && m_config.m_tools.empty() && m_profile.m_chains.empty(), "world-d.object");
		require("table" == m_config.m_frame && m_config.m_frame == m_profile.m_frame && m_config.m_calibration == m_profile.m_calibration, "world-d.calibration_revision");
		require("rgbd" == m_profile.m_format && m_profile.m_format == m_profile.m_input, "profile.format");
		require(2 == m_config.m_sources.size() && container::with(m_config.m_sources, m_profile.m_source) && container::with(m_config.m_sources, "body"), "world-d.sources");
		Source& sensor = m_config.m_sources.at(m_profile.m_source);
		const Source& body = m_config.m_sources.at("body");
		require(sensor.m_primary && sensor.m_provider == vision.m_key.m_provider_id && sensor.m_channels == _TyNames{ "identity", "pose" } && 600 == sensor.m_max_ttl, "world-d.sensor");
		require(body.m_primary && body.m_channels == _TyNames{ "ready" }, "world-d.body");
		sensor.m_generation = vision.m_key.m_generation;
		m_scope = { scope.m_session, scope.m_epoch, m_config.m_revision, id.m_value, scope.m_config };
		uint64_t ttl = std::min(cfg.m_ttl, sensor.m_max_ttl);
		auto capture = std::make_unique<replay::FileCapture>(camera, vision, replay::Config{ options.m_manifest, m_profile.m_camera, m_profile.m_calibration, 0, ttl, options.m_injection });
		auto observe = std::make_unique<vision::Observe>(vision, camera, *capture, m_scope, m_profile.m_source, ttl);
		m_camera = capture.get();
		m_vision = observe.get();
		m_routes = std::make_unique<demo::PerceptionRoutes>(*query, [&](const InstanceHandle& instance, const DefinitionKey&) -> std::unique_ptr<PerceptionEndpoint>
		{
			if (instance == camera)
			{
				return std::move(capture);
			}
			return std::move(observe);
		});
		checked(m_model.activate(m_scope, m_config, 0));
		m_body = checked(m_model.connect("body", body.m_generation));
		m_sensor = checked(m_model.connect(m_profile.m_source, sensor.m_generation));
		refresh(0, false);
	}

	void StationD::refresh(uint64_t now, bool)
	{
		ResolutionFrame current = checked(m_registry.captureResolutionFrame(now));
		const Body& body = *current.context().m_body;
		// The command latch is separate from the body's post-stop health sample.
		bool ready = body.isActive() && body.isHealthy();
		checked(m_body->ingest({ m_scope, ++m_health, now, m_config.m_sources.at("body").m_max_ttl, { { { "ready" }, ready } } }, now));
	}

	Result<Unit> StationD::start(const Command& cmd)
	{
		const Identity& id = cmd.m_identity;
		PerceptionEndpoint* endpoint = m_routes->resolve(cmd);
		if (m_stopped || m_work.has_value() || m_delivery.has_value() || nullptr == endpoint || cmd.m_effect.has_value() || cmd.m_authority != m_grant.m_revision || id.m_task != m_grant.m_task || cmd.m_object != m_grant.m_object || cmd.m_leases.empty() || !container::with(m_grant.m_operations, cmd.m_operation.m_name))
		{
			return Error("LOCAL_REJECTION", "Unauthorized or unavailable endpoint");
		}
		for (const auto& lease : cmd.m_leases)
		{
			if (lease.m_scope != m_profile.m_scope || lease.m_task != id.m_task || cmd.m_at >= lease.m_until || lease.m_claims.empty() || std::any_of(lease.m_claims.begin(), lease.m_claims.end(), [](const auto& claim)
			{
				return Access::Read != claim.second;
			}))
			{
				return Error("STALE_LEASE", "Expected active read lease");
			}
		}
		Result<Unit> result = endpoint->start(cmd);
		if (!result.ok())
		{
			m_error = result.error().m_code;
			return result.error();
		}
		m_calls.push_back(cmd);
		m_work = cmd;
		m_due = endpoint == m_camera ? m_camera->wake() : cmd.m_at + std::min(m_options.m_recognition_ms, cmd.m_deadline - cmd.m_at);
		return Unit{};
	}

	Events StationD::poll(uint64_t now)
	{
		Events events = std::exchange(m_events, {});
		if (!events.m_acks.empty())
		{
			m_due = UINT64_MAX;
		}
		if (m_delivery.has_value() && now >= m_due)
		{
			events.m_replies.push_back(std::move(*m_delivery));
			m_delivery.reset();
			m_due = UINT64_MAX;
		}
		if (m_work.has_value() && now >= m_due)
		{
			Command cmd = std::move(*m_work);
			m_work.reset();
			m_due = UINT64_MAX;
			Reply reply = m_routes->resolve(cmd)->finish(cmd, now);
			if (m_camera->error().has_value())
			{
				m_error = m_camera->error()->m_code;
				if ("DEVICE_LOST" == m_error)
				{
					const Source& sensor = m_config.m_sources.at(m_profile.m_source);
					checked(m_model.revoke(m_profile.m_source, sensor.m_generation, now));
					const RegistrySnapshot& registry = *m_registry.snapshot();
					const InstanceKey& key = cmd.m_identity.m_endpoint.m_key;
					checked(m_registry.withdrawProvider({ registry.scope(), key.m_provider_id, key.m_generation, registry.structureRevision() }, now));
					m_stopped = true;
				}
			}
			if (m_options.m_filter)
			{
				m_options.m_filter(reply);
			}
			m_replies.push_back(reply);
			if ("capture" == cmd.m_identity.m_role && "SUCCEEDED" == reply.m_state && 0 != m_options.m_delivery_ms && now < cmd.m_deadline)
			{
				m_due = now + std::min(cmd.m_deadline - now, m_options.m_delivery_ms);
				m_delivery.emplace(std::move(reply));
			}
			else
			{
				events.m_replies.push_back(std::move(reply));
			}
		}
		return events;
	}

	bool StationD::submit(const ObservationBatch& batch, uint64_t now)
	{
		if (m_stopped || !batch.m_round.has_value() || m_vision->history().empty())
		{
			return false;
		}
		const vision::Trace& trace = m_vision->history().back();
		const Round& round = *batch.m_round;
		if (round.m_stream != m_profile.m_source || round.m_frame != trace.m_capture || round.m_track != m_grant.m_object || batch.m_seq != trace.m_sequence || batch.m_sample != trace.m_sample || !batch.m_aligned || 2 != batch.m_items.size() || "identity" != batch.m_items[0].m_key.m_symbol || "pose" != batch.m_items[1].m_key.m_symbol)
		{
			m_error = "INVALID_FRAME";
			return false;
		}
		Submission& record = m_submissions.emplace_back();
		record.m_at = now;
		record.m_batch = batch;
		Result<uint64_t> revision = m_sensor->ingest(batch, now);
		if (revision.ok())
		{
			revision = m_model.sealFrame(m_scope, round, now);
		}
		if (!revision.ok())
		{
			record.m_error = revision.error().m_code;
			m_error = record.m_error;
			return false;
		}
		record.m_revision = revision.value();
		return true;
	}

	const std::vector<vision::Trace>& StationD::history() const
	{
		return m_vision->history();
	}
	WorldSnapshot StationD::view(uint64_t now)
	{
		return snapshot(now);
	}
	WorldSnapshot StationD::snapshot(uint64_t now)
	{
		return checked(m_model.snapshot(now));
	}
	_TyQuery StationD::frame(uint64_t now)
	{
		return makeQuery(checked(m_registry.captureResolutionFrame(now)));
	}
	std::shared_ptr<const strategy::ResolutionPort> StationD::resolver() const
	{
		return m_resolver;
	}
	Authority StationD::authority() const
	{
		return m_grant;
	}
	uint64_t StationD::wake() const
	{
		return m_due;
	}
	bool StationD::renewAllowed() const
	{
		return !m_stopped;
	}

	bool StationD::assign(const Authority& grant)
	{
		if (m_stopped || grant.m_ref != m_grant.m_ref || grant.m_revision != m_grant.m_revision || grant.m_object != m_grant.m_object || grant.m_operations != m_grant.m_operations || !grant.m_zones.empty())
		{
			return false;
		}
		m_grant.m_task = grant.m_task;
		return true;
	}

	void StationD::clear()
	{
		m_delivery.reset();
		m_routes->reset();
		m_work.reset();
		m_due = UINT64_MAX;
	}

	void StationD::cancel(const Identity& id)
	{
		if ((m_work.has_value() && id == m_work->m_identity) || (m_delivery.has_value() && id == m_delivery->m_identity))
		{
			clear();
		}
	}

	void StationD::stop(uint64_t id, const _TyNames& targets, uint64_t now)
	{
		m_stopped = true;
		clear();
		for (const auto& target : targets)
		{
			m_events.m_acks.push_back({ m_profile.m_scope, id, now, target, true });
		}
		if (!m_events.m_acks.empty())
		{
			m_due = now;
		}
	}

	void StationD::close(uint64_t now)
	{
		m_stopped = true;
		clear();
		m_camera->revoke();
		checked(m_model.close(m_scope, now));
		checked(m_registry.close(now));
	}

	void StationD::finish(uint64_t now)
	{
		close(now);
	}
	bool StationD::reset(uint64_t, const std::string&, uint64_t)
	{
		return false;
	}
	bool StationD::review(uint64_t, const std::string&, bool, uint64_t)
	{
		return false;
	}
	ImpactToken StationD::invalidate(const Impact&, uint64_t)
	{
		throw Error("PERMISSION_DENIED", "Read only");
	}
	VerificationWindow StationD::open(const ImpactToken&, uint64_t, uint64_t)
	{
		throw Error("PERMISSION_DENIED", "Read only");
	}
	VerificationReport StationD::verify(const VerificationWindow&, const Condition&, const _TyBindings&, uint64_t)
	{
		throw Error("PERMISSION_DENIED", "Read only");
	}
}

#include "station.h"

namespace robotmind::demo
{
	namespace
	{
		PerceptionRoutes bindPerception(Fixture& fixture, uint64_t now, simulation::Perception& simulation, _TyEndpointFactory&& factory)
		{
			_TyQuery query = makeQuery(checked(fixture.m_runtime.captureResolutionFrame(now)));
			if (factory)
			{
				return PerceptionRoutes(*query, std::move(factory));
			}
			return PerceptionRoutes(*query, [&simulation](const InstanceHandle& instance, const DefinitionKey& operation)
			{
				return simulation.bind(instance, operation);
			});
		}
	}

	Station::Station(Fixture& fixture, const Config& cfg, uint64_t now, _TyEndpointFactory&& factory) : m_fixture(fixture), m_body(checked(fixture.m_model.connect("body", 1))), m_pose{ { 0.31, 0, 0.1 }, { 0, 0, 0, 1 }, fixture.m_profile.m_frame, fixture.m_profile.m_calibration }, m_source(fixture.m_case.m_supported), m_ttl(std::min(cfg.m_ttl, fixture.m_config.m_sources.at("sensor").m_max_ttl)), m_simulation(*this, fixture.m_profile, m_faults), m_perception(bindPerception(fixture, now, m_simulation, std::move(factory)))
	{
		const Scenario& scene = fixture.m_case;
		m_authority = { "operator", "t1", scene.m_object, {}, { "delivery" }, 1 };
		for (const auto& [key, entry] : fixture.m_runtime.snapshot()->entries())
		{
			m_authority.m_operations.insert(entry.m_instance.getDefinitionKey().m_name);
		}
		if (scene.m_mass.has_value())
		{
			m_scene.apply({ { "mass" }, *scene.m_mass, "kg" });
		}
		if (scene.m_width.has_value())
		{
			m_scene.apply({ { "width" }, *scene.m_width, "m" });
		}
		m_scene.apply({ { "graspable" }, scene.m_jaw });
		m_scene.apply({ { "suctionable" }, scene.m_cup });
		ObservationBatch initial = sample(now);
		if (!scene.m_pose)
		{
			container::remove_at(initial.m_items, [](const Observation& obs)
			{
				return "pose" == obs.m_key.m_symbol;
			});
		}
		require(submit(initial, now), "initial");
	}

	void Station::relocate(const std::string& surface, uint64_t now)
	{
		require(m_attached.empty() && container::with(m_fixture.m_config.m_surfaces, surface), "surface");
		m_source = "source" == surface;
		m_pad = "delivery_pad" == surface;
		m_alternate = "alternate" == surface;
		m_pose.m_xyz[0] = m_pad ? 0.5 : m_alternate ? 0.25
		                                            : 0.31;
		require(submit(sample(now), now), "relocate");
	}

	ObservationBatch Station::sample(uint64_t at)
	{
		m_scene.apply({ { "identity" }, m_identity });
		m_scene.apply({ { "pose" }, m_pose });
		m_scene.apply({ { "support", "source" }, m_source });
		if (m_fixture.m_case.m_two_sources)
		{
			m_scene.apply({ { "support", "alternate" }, m_alternate });
		}
		m_scene.apply({ { "support", "delivery_pad" }, m_pad });
		m_scene.apply({ { "occupied" }, !m_attached.empty() });
		for (const auto& tool : m_fixture.m_config.m_tools)
		{
			m_scene.apply({ { "engaged", tool }, tool == m_attached });
			if (tool == m_attached)
			{
				m_scene.apply({ { "toolPose", tool }, m_pose });
			}
		}
		return m_scene.sample(m_fixture.m_scope, m_fixture.m_config.m_sources.at("sensor").m_channels, m_seq + 1, at, m_ttl, Round{ "scene", m_fixture.m_case.m_object, m_round + 1 });
	}

	ObservationBatch Station::capture(uint64_t now)
	{
		uint64_t sampleAt = has("old") ? 0 : has("same") ? m_last_sample
		                                                 : now;
		m_drop = m_drop || has("drop");
		return sample(sampleAt);
	}

	bool Station::submit(const ObservationBatch& batch, uint64_t now)
	{
		if (m_drop || !batch.m_round.has_value() || !m_fixture.m_sensor->ingest(batch, now).ok())
		{
			return false;
		}
		m_seq = batch.m_seq;
		m_round = batch.m_round->m_frame;
		m_last_sample = batch.m_sample;
		return m_fixture.m_model.sealFrame(m_fixture.m_scope, *batch.m_round, now).ok();
	}

	void Station::refresh(uint64_t now, bool held)
	{
		if (m_disable_refresh || m_frozen)
		{
			return;
		}
		checked(m_body->ingest({ m_fixture.m_scope, ++m_body_seq, now, m_ttl, { { { "ready" }, m_ready } } }, now));
		if (held && now > m_last_sample)
		{
			submit(sample(now), now);
		}
		else if (m_work.has_value() && m_work->m_effect.has_value() && now - m_last_sample >= 400)
		{
			ObservationBatch batch = sample(now);
			batch.m_round.reset();
			container::remove_at(batch.m_items, [&](const Observation& obs)
			{
				const std::string& key = obs.m_key.m_symbol;
				return "identity" != key && "mass" != key && "width" != key && "suctionable" != key && "graspable" != key && (ImpactKind::Move != *m_work->m_effect || ("occupied" != key && "engaged" != key));
			});
			checked(m_fixture.m_sensor->ingest(batch, now));
			++m_seq;
			m_last_sample = now;
		}
	}

	WorldSnapshot Station::snapshot(uint64_t now)
	{
		return checked(m_fixture.m_model.snapshot(now));
	}

	void Station::disconnect(uint64_t now)
	{
		const RegistrySnapshot& view = *m_fixture.m_runtime.snapshot();
		std::string provider = "jaw_provider";
		if (m_work.has_value())
		{
			provider = "cup" == m_work->m_tool ? "cup_provider" : "jaw_provider";
			for (const auto& fault : m_script)
			{
				if ("disconnect" == fault.m_kind && fault.m_hit && !fault.m_role.empty())
				{
					const auto vIter = std::find_if(m_calls.rbegin(), m_calls.rend(), [&](const Command& cmd)
					{
						return fault.m_role == cmd.m_identity.m_role;
					});
					require(m_calls.rend() != vIter, "unbound disconnect role");
					provider = vIter->m_identity.m_endpoint.m_key.m_provider_id;
				}
			}
		}
		checked(m_fixture.m_runtime.withdrawProvider({ view.scope(), provider, view.providers().at(provider), view.structureRevision() }, now));
	}

	_TyQuery Station::frame(uint64_t now)
	{
		if (nullptr != m_disconnect_after_bind && !m_disconnect_after_bind->empty() && "ACQUIRED" == m_disconnect_after_bind->back().m_type)
		{
			require(m_calls.empty(), "late disconnect injection");
			m_disconnect_after_bind = nullptr;
			disconnect(now);
		}
		return makeQuery(checked(m_fixture.m_runtime.captureResolutionFrame(now)));
	}

	ImpactToken Station::invalidate(const Impact& impact, uint64_t now)
	{
		return m_tokens.emplace_back(checked(m_fixture.m_model.invalidate(impact, now)));
	}

	VerificationWindow Station::open(const ImpactToken& token, uint64_t after, uint64_t deadline)
	{
		return m_windows.emplace_back(checked(m_fixture.m_model.beginVerification(token, after, deadline, after)));
	}

	VerificationReport Station::verify(const VerificationWindow& window, const Condition& post, const _TyBindings& args, uint64_t now)
	{
		return checked(m_fixture.m_model.verify(window, post, args, now));
	}

	bool Station::assign(const Authority& grant)
	{
		if (grant.m_ref != m_authority.m_ref || grant.m_object != m_authority.m_object || grant.m_revision != m_authority.m_revision)
		{
			return false;
		}
		m_authority.m_task = grant.m_task;
		return true;
	}

	Authority Station::authority() const
	{
		return m_authority;
	}

	bool Station::renewAllowed() const
	{
		return !m_no_renew && m_renew;
	}

	bool Station::has(const std::string& kind) const
	{
		return container::with(m_faults, kind);
	}

	Result<Unit> Station::start(const Command& cmd)
	{
		const Identity& id = cmd.m_identity;
		if (m_stopped || cmd.m_at >= cmd.m_deadline || m_work.has_value() || id.m_endpoint.m_scope != m_fixture.m_profile.m_scope || !container::with(m_fixture.m_runtime.snapshot()->entries(), id.m_endpoint.m_key))
		{
			return Error("LOCAL_REJECTION", "Endpoint unavailable");
		}
		m_faults.clear();
		for (auto& fault : m_script)
		{
			if (id.m_stage != fault.m_stage || (!fault.m_step.empty() && id.m_step != fault.m_step) || (!fault.m_role.empty() && id.m_role != fault.m_role && "disconnect" != fault.m_kind))
			{
				continue;
			}
			if (++fault.m_seen == fault.m_occurrence)
			{
				fault.m_hit = true;
				m_faults.insert(fault.m_kind);
			}
		}
		if (has("reject"))
		{
			return Error("LOCAL_REJECTION", "Device refused");
		}
		if ("capture" == id.m_role || "observe" == id.m_role)
		{
			PerceptionEndpoint* endpoint = m_perception.resolve(cmd);
			if (nullptr == endpoint)
			{
				return Error("LOCAL_REJECTION", "Endpoint unavailable");
			}
			Result<Unit> result = endpoint->start(cmd);
			if (!result.ok())
			{
				return result.error();
			}
		}
		m_calls.push_back(cmd);
		m_work = cmd;
		m_effect_at = cmd.m_at + (has("slow") ? 750 : cmd.m_effect.has_value() ? 45
		                                                                       : 5);
		if (has("delayed"))
		{
			m_effect_at = cmd.m_deadline + 1;
		}
		if (has("freeze"))
		{
			m_frozen = true;
		}
		if (has("renew_fail"))
		{
			m_renew = false;
		}
		if (has("missing_ack"))
		{
			m_missing = true;
		}
		if (has("revoke"))
		{
			++m_authority.m_revision;
		}
		if (has("overflow"))
		{
			m_queue[cmd.m_at + 1].m_replies.resize(65);
		}
		if (has("cancel"))
		{
			m_queue[cmd.m_at + 1].m_control = "CANCEL_REQUESTED";
		}
		if (has("stop"))
		{
			m_queue[m_effect_at].m_control = "STOP_REQUESTED";
		}
		if (has("noise"))
		{
			auto& list = m_queue[cmd.m_at + 1].m_replies;
			Reply reply{ id, 2, cmd.m_at, "RUNNING", "NONE" };
			list.push_back(reply);
			list.push_back(reply);
			reply.m_seq = 1;
			list.push_back(reply);
			++reply.m_identity.m_endpoint.m_key.m_generation;
			list.push_back(reply);
		}
		return Unit{};
	}

	Reply Station::execute(const Command& cmd, uint64_t now)
	{
		const Identity& id = cmd.m_identity;
		const std::string& role = id.m_role;
		const BindingProfile& p = m_fixture.m_profile;
		Reply ev{ id, 3, now, "SUCCEEDED", cmd.m_effect.has_value() ? "APPLIED" : "NONE", true };
		if (has("no_effect"))
		{
			ev.m_state = "FAILED";
			ev.m_impact = "NONE";
			return ev;
		}
		if ("capture" == role || "observe" == role)
		{
			PerceptionEndpoint* endpoint = m_perception.resolve(cmd);
			if (nullptr == endpoint)
			{
				return Reply{ id, 3, now, "FAILED", "NONE", true };
			}
			ev = endpoint->finish(cmd, now);
		}
		else if ("move" == role)
		{
			if (!m_attached.empty())
			{
				const auto& target = std::get<_TyValues>(cmd.m_args.front().m_value.m_value);
				const auto& coords = std::get<PropertyValue::_TyArray>(target.at("translation_m").m_value);
				for (const auto& [key, chain] : p.m_chains)
				{
					if (chain.m_tool == m_attached)
					{
						for (size_t i = 0; i < 3; ++i)
						{
							m_pose.m_xyz[i] = std::get<double>(coords[i].m_value) + p.m_base[i] - chain.m_offset[i];
						}
					}
				}
				m_source = has("supported");
				m_alternate = false;
			}
			ev.m_output = { { "actual_pose", cmd.m_args.front().m_value, "" }, { "reached", { true }, "" } };
		}
		else if ("close" == role || "on" == role)
		{
			bool contact = !has("empty");
			if (contact)
			{
				m_attached = cmd.m_tool;
			}
			if ("close" == role)
			{
				ev.m_output = { { "actual_opening_m", contact ? PropertyValue{ *m_fixture.m_case.m_width } : cmd.m_args.front().m_value, "m" }, { "contact", { contact }, "" }, { "stop_reason", { std::string(contact ? "CONTACT" : "TARGET") }, "" } };
			}
			else
			{
				ev.m_output = { { "enabled", { true }, "" }, { "pressure_status", { std::string(has("unstable") ? "UNSTABLE" : "STABLE") }, "" } };
			}
		}
		else
		{
			if (!m_attached.empty())
			{
				if (!has("stuck") && !has("residual"))
				{
					m_attached.clear();
				}
				m_pad = !has("floating");
			}
			if ("open" == role)
			{
				ev.m_output = { { "actual_opening_m", cmd.m_args.front().m_value, "m" }, { "contact", { false }, "" }, { "reached", { true }, "" } };
			}
			else
			{
				ev.m_output = { { "enabled", { false }, "" }, { "pressure_status", { std::string(has("residual") ? "RESIDUAL" : "RELEASED") }, "" } };
			}
		}
		if (has("disconnect"))
		{
			disconnect(now);
		}
		if (has("invalid"))
		{
			ev.m_output.clear();
		}
		if (has("ready"))
		{
			m_ready = false;
			refresh(now, false);
		}
		if (has("lost") || has("monitor"))
		{
			m_identity = false;
			checked(m_fixture.m_sensor->ingest({ m_fixture.m_scope, ++m_seq, now, m_ttl, { { { "identity" }, false } } }, now));
		}
		if (has("mass"))
		{
			m_scene.apply({ { "mass" }, 50.0, "kg" });
		}
		return ev;
	}

	Events Station::poll(uint64_t now)
	{
		Events out;
		const auto mIter = m_queue.begin();
		if (m_queue.end() != mIter && mIter->first <= now)
		{
			out = std::move(mIter->second);
			m_queue.erase(mIter);
		}
		if (m_effect_at <= now)
		{
			Reply ev = execute(*m_work, now);
			if (has("late"))
			{
				m_queue[m_work->m_deadline + 100].m_replies.push_back(std::move(ev));
			}
			else
			{
				out.m_replies.push_back(std::move(ev));
				m_work.reset();
			}
			m_effect_at = UINT64_MAX;
		}
		return out;
	}

	uint64_t Station::wake() const
	{
		return m_queue.empty() ? m_effect_at : std::min(m_effect_at, m_queue.begin()->first);
	}

	void Station::inject(uint64_t at, Events&& events)
	{
		m_queue[at] = std::move(events);
	}

	void Station::close(uint64_t now)
	{
		m_perception.reset();
		m_fixture.m_sensor.reset();
		m_body.reset();
		checked(m_fixture.m_model.close(m_fixture.m_scope, now));
		checked(m_fixture.m_runtime.close(now));
	}

	void Station::cancel(const Identity&)
	{
		++m_cancels;
	}

	void Station::stop(uint64_t id, const _TyNames& targets, uint64_t now)
	{
		m_perception.reset();
		++m_stops;
		m_stop = id;
		m_stopped = true;
		m_work.reset();
		m_effect_at = UINT64_MAX;
		for (const auto& target : targets)
		{
			if ((m_no_ack || m_missing) && target == *targets.begin())
			{
				continue;
			}
			m_queue[now + 20].m_acks.push_back({ m_fixture.m_profile.m_scope, id, now + 20, target, true });
		}
	}

	bool Station::review(uint64_t id, const std::string& authority, bool takeover, uint64_t now)
	{
		if (id != m_stop || "reviewer" != authority || !m_stopped)
		{
			return false;
		}
		refresh(now, true);
		return takeover || m_attached.empty();
	}

	bool Station::reset(uint64_t id, const std::string& authority, uint64_t now)
	{
		if (id != m_stop || "supervisor" != authority || !m_stopped || !m_ready || !m_attached.empty())
		{
			return false;
		}
		refresh(now, true);
		m_stopped = false;
		return true;
	}
}

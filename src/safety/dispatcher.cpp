#include "../execution/internal.h"
#include <robotmind/domain/geometry.h>
#include <robotmind/ports/reasons.h>

namespace robotmind::execution
{
	PropertyValue observations(const ObservationBatch& batch, const std::string& object, const std::string& source)
	{
		PropertyValue::_TyArray records;
		records.reserve(batch.m_items.size());
		for (const auto& obs : batch.m_items)
		{
			PropertyValue value;
			if (const Pose* pose = std::get_if<Pose>(&obs.m_value); nullptr != pose)
			{
				const _TyPoint& p = pose->m_xyz;
				const _TyRotation& q = pose->m_rotation;
				value.m_value = _TyValues{ { "frame_id", { pose->m_frame } }, { "calibration_revision", { std::to_string(pose->m_calibration) } }, { "translation_m", { PropertyValue::_TyArray{ { p[0] }, { p[1] }, { p[2] } } } }, { "rotation_xyzw", { PropertyValue::_TyArray{ { q[0] }, { q[1] }, { q[2] }, { q[3] } } } } };
			}
			else if (const double* number = std::get_if<double>(&obs.m_value); nullptr != number)
			{
				value.m_value = *number;
			}
			else if (const bool* flag = std::get_if<bool>(&obs.m_value); nullptr != flag)
			{
				value.m_value = *flag;
			}
			else
			{
				value.m_value = obs.m_missing;
			}
			records.push_back({ _TyValues{ { "object_id", { object } }, { "predicate", { obs.m_key.m_symbol } }, { "qualifier", { obs.m_key.m_id } }, { "unit", { obs.m_unit } }, { "source", { source } }, { "sample_time_ms", { static_cast<int64_t>(batch.m_sample) } }, { "value", std::move(value) } } });
		}
		return { std::move(records) };
	}

	namespace
	{
		bool frameMatches(const PropertyValue& image, const BindingProfile& profile, uint64_t id, uint64_t now, uint64_t ttl)
		{
			const _TyValues& data = std::get<_TyValues>(image.m_value);
			uint64_t sample = std::get<int64_t>(data.at("sample_time_ms").m_value);
			return sample <= now && now - sample < ttl && std::get<int64_t>(data.at("epoch").m_value) == static_cast<int64_t>(profile.m_scope.m_epoch) && std::get<std::string>(data.at("frame_id").m_value) == std::to_string(id) && std::get<std::string>(data.at("source").m_value) == profile.m_camera && std::get<std::string>(data.at("format").m_value) == profile.m_format && std::get<std::string>(data.at("body_id").m_value) == profile.m_scope.m_body_id.m_value && std::get<std::string>(data.at("calibration_revision").m_value) == std::to_string(profile.m_calibration);
		}

		bool targetMatches(const Command& cmd, const std::string& stage, const BindingProfile& profile, const CombinationReport& row, const WorldSnapshot& view, const StepRequest& req)
		{
			if (cmd.m_args.size() < 3)
			{
				return false;
			}
			const _TyValues* target = std::get_if<_TyValues>(&cmd.m_args.front().m_value.m_value);
			if (nullptr == target || !container::with(*target, std::string("translation_m")) || !container::with(*target, std::string("rotation_xyzw")))
			{
				return false;
			}
			const auto* xyz = std::get_if<PropertyValue::_TyArray>(&target->at("translation_m").m_value);
			const auto* rotation = std::get_if<PropertyValue::_TyArray>(&target->at("rotation_xyzw").m_value);
			const double* speed = std::get_if<double>(&cmd.m_args[1].m_value.m_value);
			const std::string* tcp = std::get_if<std::string>(&cmd.m_args[2].m_value.m_value);
			if (nullptr == xyz || 3 != xyz->size() || nullptr == rotation || 4 != rotation->size() || nullptr == speed || nullptr == tcp)
			{
				return false;
			}
			Pose pose;
			if ("PickUp" == req.m_skill)
			{
				const Pose* current = std::get_if<Pose>(&view.find({ "pose" }).m_value);
				if (nullptr == current)
				{
					return false;
				}
				pose = *current;
			}
			else
			{
				const auto zoneArg = req.m_args.find("z");
				if (req.m_args.end() == zoneArg)
				{
					return false;
				}
				const auto targetIter = profile.m_targets.find(zoneArg->second.m_id);
				if (profile.m_targets.end() == targetIter)
				{
					return false;
				}
				pose.m_xyz = targetIter->second;
			}
			for (const auto& [device, chain] : profile.m_chains)
			{
				if (chain.m_tcp != row.m_tcp || chain.m_tool != row.m_tool)
				{
					continue;
				}
				pose = compose(pose, Pose{ chain.m_offset });
				if ("approach" != stage && "lower" != stage)
				{
					pose.m_xyz[2] += profile.m_height;
				}
				for (size_t i = 0; i < 3; ++i)
				{
					const double* coord = std::get_if<double>(&(*xyz)[i].m_value);
					double pos = pose.m_xyz[i] - profile.m_base[i];
					if (nullptr == coord || pos != *coord || pos < profile.m_min[i] || pos > profile.m_max[i])
					{
						return false;
					}
				}
				for (size_t i = 0; i < 4; ++i)
				{
					const double* q = std::get_if<double>(&(*rotation)[i].m_value);
					if (nullptr == q || pose.m_rotation[i] != *q)
					{
						return false;
					}
				}
				return std::hypot(std::get<double>((*xyz)[0].m_value), std::get<double>((*xyz)[1].m_value), std::get<double>((*xyz)[2].m_value)) <= profile.m_reach && profile.m_speed == *speed && row.m_tcp == *tcp;
			}
			return false;
		}
	}

	bool Runtime::allowed(const StepRequest& req) const
	{
		return 0 != m_auth.m_revision && req.m_task == m_auth.m_task && container::with(req.m_args, "o") && req.m_args.at("o").m_id == m_auth.m_object && (!req.m_destination.has_value() || container::with(m_auth.m_zones, req.m_destination->m_id)) && (!container::with(req.m_args, "z") || container::with(m_auth.m_zones, req.m_args.at("z").m_id));
	}

	bool Runtime::healthy(const _TyQuery& frame, const _TyRoles& roles) const
	{
		const auto& entries = frame->entries();
		for (const auto& [role, handle] : roles)
		{
			const auto mIter = entries.find(handle.m_key);
			if (handle.m_scope != frame->scope() || entries.end() == mIter || Availability::Available != mIter->second.m_assessment.m_status)
			{
				return false;
			}
		}
		return true;
	}

	bool Runtime::holds(const WorldSnapshot& view, const std::vector<Condition>& list) const
	{
		for (const auto& node : list)
		{
			Result<Evaluation> result = evaluate(node, m_bound->m_request.m_args, view, {}, binding().m_tool);
			if (!result.ok() || Truth::True != result.value().m_root.m_truth)
			{
				return false;
			}
		}
		return true;
	}

	std::string Runtime::gate(const Command& cmd, const _TyQuery& frame, const WorldSnapshot& view) const
	{
		const Identity& id = cmd.m_identity;
		const CombinationReport& row = binding();
		Authority auth = m_ports.authority();
		if (m_latched || m_shutdown || !m_control.empty() || 0 != m_inflight || !m_resources.isolated().empty())
		{
			return "STOP_LATCHED";
		}
		if (m_now >= cmd.m_deadline || (!m_sent && m_now >= row.m_until))
		{
			return "DEADLINE_EXCEEDED";
		}
		if (auth.m_ref != m_auth.m_ref || cmd.m_authority != auth.m_revision || !allowed(request()) || !container::with(auth.m_operations, cmd.m_operation.m_name))
		{
			return "PERMISSION_DENIED";
		}
		const auto roleIter = row.m_roles.find(id.m_role);
		if (view.m_scope != row.m_dependencies.m_scope || m_profile.m_revision != m_bound->m_profile_revision || m_profile.m_calibration != view.m_config->m_calibration || row.m_roles.end() == roleIter || id.m_endpoint != roleIter->second || id.m_stage != m_stage || id.m_role != ("OBSERVING" == m_phase ? m_read : method().m_stages.at(m_index).m_role) || !healthy(frame, row.m_roles) || !healthy(frame, row.m_witness))
		{
			return "REQUIRED_BINDING_LOST";
		}
		const auto& entries = frame->entries();
		const auto capIter = entries.find(id.m_endpoint.m_key);
		if (entries.end() == capIter)
		{
			return "REQUIRED_BINDING_LOST";
		}
		const CapabilityView& cap = capIter->second;
		for (const auto& lease : cmd.m_leases)
		{
			if (!m_resources.valid(lease) || lease.m_task != id.m_task)
			{
				return "STALE_LEASE";
			}
		}
		for (const auto& [key, mode] : cap.m_resources)
		{
			bool covered = false;
			for (const auto& lease : cmd.m_leases)
			{
				covered = covered || (container::with(lease.m_claims, key) && lease.m_claims.at(key) >= mode);
			}
			if (!covered)
			{
				return "STALE_LEASE";
			}
		}
		if (!holds(view, skill().m_hold))
		{
			return "HOLD_LOST";
		}
		if ("observe" == id.m_role && !frameMatches(m_image, m_profile, m_image_id, m_now, std::min(m_cfg.m_ttl, view.m_config->m_sources.at(m_profile.m_source).m_max_ttl)))
		{
			return "INVALID_FRAME";
		}
		ResolutionRequest probe;
		probe.m_request_id = std::to_string(id.m_id);
		probe.m_options.m_required = id.m_endpoint;
		probe.m_options.m_deadline = cmd.m_deadline;
		probe.m_requirement.m_minimum = cmd.m_operation;
		probe.m_requirement.m_args = cmd.m_args;
		Result<ResolutionReport> result = frame->probe(probe);
		if (!result.ok() || ResolutionStatus::Selected != result.value().m_status)
		{
			return "INVALID_ARGUMENT";
		}
		if (!cmd.m_effect.has_value())
		{
			return "";
		}
		const double* mass = std::get_if<double>(&view.find({ "Mass" }).m_value);
		if (nullptr == mass || *mass > row.m_limits.at("limit_kg"))
		{
			return "OUT_OF_RANGE";
		}
		if ("PickUp" == request().m_skill)
		{
			if (!holds(view, method().m_applicable) || Truth::True != view.find({ "PlacementAllowed", request().m_destination->m_id }).truth())
			{
				return "NO_RELEASE_PATH";
			}
			if (container::with(row.m_limits, "width_m"))
			{
				const double* width = std::get_if<double>(&view.find({ "Width" }).m_value);
				if (nullptr == width || *width != row.m_limits.at("width_m"))
				{
					return "OUT_OF_RANGE";
				}
			}
			if ("lift" == m_template)
			{
				if (!m_contact || Truth::True != view.find({ "engaged", row.m_tool }).truth() || Truth::True != view.find({ "occupied" }).truth())
				{
					return "HOLD_LOST";
				}
			}
			else if (!holds(view, skill().m_pre))
			{
				return "STALE_FACT";
			}
		}
		else if ("retreat" == m_template ? !free(view) : !holds(view, skill().m_pre))
		{
			return "HOLD_LOST";
		}
		if ("move" == id.m_role && !targetMatches(cmd, m_template, m_profile, row, view, request()))
		{
			return "UNREACHABLE";
		}
		return "";
	}

	Result<std::string> Runtime::replay(const Command& cmd)
	{
		Authority auth = m_ports.authority();
		if (cmd.m_identity.m_endpoint.m_scope != m_profile.m_scope || cmd.m_authority != auth.m_revision || cmd.m_identity.m_task != auth.m_task || cmd.m_object != auth.m_object || !container::with(auth.m_operations, cmd.m_operation.m_name))
		{
			return Error("STALE_BINDING", "Scope or authority mismatch");
		}
		const auto mIter = m_commands.find(cmd.m_identity.m_id);
		if (m_commands.end() == mIter)
		{
			return Error("NOT_FOUND", "Unknown command");
		}
		const Ticket& ticket = mIter->second;
		if (cmd != ticket.m_cmd)
		{
			return Error("IDEMPOTENCY_CONFLICT", "Command content changed");
		}
		audit("COMMAND_DUPLICATE", {}, cmd.m_identity.m_id);
		return ticket.m_closed ? (ticket.m_last.has_value() ? ticket.m_last->m_state : std::string("CLOSED")) : std::string("IN_FLIGHT");
	}

	void Runtime::dispatch(const std::string& role)
	{
		const CombinationReport& row = binding();
		bool read = "capture" == role || "observe" == role;
		std::string key = read ? role : m_template;
		m_next_id = after(m_next_id, 1);
		Identity id{ row.m_roles.at(role), request().m_task, request().m_step, m_stage, role, m_active->m_result.m_attempt, m_next_id };
		Command cmd{ id, row.m_versions.at(role), row.m_inputs.at(key), row.m_tool, m_auth.m_object, m_now, m_stage_end, m_auth.m_revision, { *m_step } };
		if (m_keep.has_value())
		{
			cmd.m_leases.push_back(*m_keep);
		}
		if ("observe" == role)
		{
			cmd.m_args.insert(cmd.m_args.begin(), Argument{ "frame", m_image, "" });
		}
		if (!read)
		{
			cmd.m_effect = "move" == role ? ImpactKind::Move : "PlaceObject" == request().m_skill ? ImpactKind::Release
			                                                                                      : ImpactKind::Grip;
			if ("move" == role)
			{
				std::get<_TyValues>(cmd.m_args.front().m_value.m_value).at("sample_time_ms").m_value = static_cast<int64_t>(m_now);
			}
		}
		_TyQuery frame = m_ports.frame(m_now);
		WorldSnapshot view = m_ports.snapshot(m_now);
		std::string reason = gate(cmd, frame, view);
		StageBudget& budget = stageBudget();
		bool capture = "capture" == role;
		if (reason.empty())
		{
			if (capture && budget.m_samples > m_cfg.m_extra)
			{
				reason = "MISSING_EVIDENCE";
			}
			else if (!read && (budget.m_attempts > m_cfg.m_retries || (0 != budget.m_attempts && "RETRY" != m_resume)))
			{
				reason = "RETRY_EXHAUSTED";
			}
		}
		std::string decision = reason.empty() ? "ALLOW" : m_keep.has_value() ? "STOP"
		                                                                     : "DENY";
		audit("GATE", { { "decision", decision }, { "reason", reason }, { "role", role }, { "instance", endpoint(id.m_endpoint) }, { "lease", receipt(*m_step) }, { "carry", m_keep.has_value() ? receipt(*m_keep) : "" }, { "world", std::to_string(view.m_revision) } }, m_next_id);
		if (!reason.empty())
		{
			fail(reason);
			return;
		}
		// Reserve budget before pre-start invalidation. A local rejection rolls
		// back the attempt count, while conservatively sealing the fence and
		// halting any active carry.
		if (capture)
		{
			++budget.m_samples;
		}
		else if (!read)
		{
			++budget.m_attempts;
		}
		Ticket& ticket = m_commands.try_emplace(m_next_id, Ticket{ std::move(cmd) }).first->second;
		const Command& issued = ticket.m_cmd;
		if (issued.m_effect.has_value())
		{
			if (ImpactKind::Release == *issued.m_effect && m_carry.has_value())
			{
				m_carry->m_state = "RELEASING";
				audit("RELEASING", {}, m_next_id);
			}
			m_pending = m_ports.invalidate({ *issued.m_effect, std::to_string(id.m_attempt), std::to_string(m_next_id), row.m_tool, view.m_scope }, m_now);
			audit("INVALIDATE", { { "token", std::to_string(m_pending->m_id) } }, m_next_id);
		}
		Result<Unit> started = m_ports.start(issued);
		if (!started.ok())
		{
			if (capture)
			{
				--budget.m_samples;
			}
			else if (!read)
			{
				--budget.m_attempts;
			}
			ticket.m_closed = true;
			audit("LOCAL_REJECT", { { "code", started.error().m_code } }, m_next_id);
			if (m_pending.has_value())
			{
				openWindow();
			}
			fail(started.error().m_code);
			return;
		}
		if (!read)
		{
			obligation().m_started = true;
		}
		m_inflight = m_next_id;
		m_sent = true;
		m_due = UINT64_MAX;
		m_active->m_result.m_state = "DISPATCHED";
		audit("START", { { "obligation", m_aux ? "LocateObject" : request().m_skill }, { "phase", stageKey() }, { "attempts", std::to_string(budget.m_attempts) }, { "samples", std::to_string(budget.m_samples) }, { "operation", issued.m_operation.m_name }, { "provider", endpoint(id.m_endpoint) }, { "version", std::to_string(issued.m_operation.m_major) + "." + std::to_string(issued.m_operation.m_minor) }, { "deadline", std::to_string(issued.m_deadline) }, { "tcp", row.m_tcp } }, m_inflight);
	}

	void Runtime::consume(const Reply& ev)
	{
		uint64_t id = ev.m_identity.m_id;
		const auto mIter = m_commands.find(id);
		if (m_commands.end() == mIter || ev.m_identity != mIter->second.m_cmd.m_identity || 0 == ev.m_seq)
		{
			audit("FOREIGN", {}, id);
			return;
		}
		Ticket& ticket = mIter->second;
		const Command& cmd = ticket.m_cmd;
		if (id != m_inflight || ticket.m_closed || m_latched)
		{
			audit("LATE", { { "status", ev.m_state } }, id);
			return;
		}
		if (ev.m_sample > m_now || ev.m_sample < cmd.m_at)
		{
			halt("PROTOCOL_ERROR");
			return;
		}
		if (ticket.m_last.has_value() && ev.m_seq <= ticket.m_last->m_seq)
		{
			if (ev.m_seq == ticket.m_last->m_seq && ev != *ticket.m_last)
			{
				halt("PROTOCOL_ERROR");
				return;
			}
			audit("DUPLICATE", {}, id);
			return;
		}
		ticket.m_last = ev;
		audit("REPLY", { { "status", ev.m_state }, { "seq", std::to_string(ev.m_seq) }, { "impact", ev.m_impact }, { "sample", std::to_string(ev.m_sample) } }, id);
		if ("ACCEPTED" == ev.m_state || "RUNNING" == ev.m_state)
		{
			return;
		}
		bool physical = cmd.m_effect.has_value();
		if ("FAILED" == ev.m_state && "NONE" == ev.m_impact && ev.m_still && physical && !m_keep.has_value() && 0 == m_index)
		{
			ticket.m_closed = true;
			m_inflight = 0;
			openWindow();
			if (stageBudget().m_attempts > m_cfg.m_retries)
			{
				fail("RETRY_EXHAUSTED");
				return;
			}

			++m_active->m_result.m_attempt;
			audit("RETRY");
			m_resume = "RETRY";
			observe();
			return;
		}
		if ("SUCCEEDED" != ev.m_state || !ev.m_still || ev.m_impact != (physical ? "APPLIED" : "NONE"))
		{
			halt("OUTCOME_UNKNOWN");
			return;
		}
		_TyQuery frame = m_ports.frame(m_now);
		const auto& entries = frame->entries();
		const auto capIter = entries.find(ev.m_identity.m_endpoint.m_key);
		if (entries.end() == capIter)
		{
			halt("REQUIRED_BINDING_LOST");
			return;
		}
		const CapabilityDefinition& definition = capIter->second.m_definition;
		Result<_TyValues> checked = definition.validateOutput(ev.m_output);
		if (!checked.ok())
		{
			halt("INVALID_OUTPUT");
			return;
		}
		const _TyValues& values = checked.value();
		const std::string& role = ev.m_identity.m_role;
		if ("move" == role && values.at("actual_pose") != cmd.m_args.front().m_value)
		{
			halt("POSE_MISMATCH");
			return;
		}
		if ("open" == role && (values.at("actual_opening_m") != cmd.m_args.front().m_value || std::get<bool>(values.at("contact").m_value)))
		{
			halt("OPEN_FAILED");
			return;
		}
		if ("close" == role)
		{
			m_contact = std::get<bool>(values.at("contact").m_value) && "CONTACT" == std::get<std::string>(values.at("stop_reason").m_value);
		}
		if ("on" == role)
		{
			m_contact = "STABLE" == std::get<std::string>(values.at("pressure_status").m_value);
		}
		if ("off" == role && "RELEASED" != std::get<std::string>(values.at("pressure_status").m_value))
		{
			halt("RESIDUAL");
			return;
		}
		ticket.m_closed = true;
		m_inflight = 0;
		m_due = m_now;
		if (physical)
		{
			m_active->m_result.m_impact = "APPLIED";
			openWindow();
			if ("lift" == m_template || "retreat" == m_template)
			{
				++m_index;
				m_phase = "STAGING";
				return;
			}
			observe();
			return;
		}
		if ("capture" == role)
		{
			m_image = values.at("frame");
			m_image_id = id;
			if ("OBSERVING" == m_phase)
			{
				m_read = "observe";
				return;
			}
		}
		else
		{
			if (!ev.m_batch.has_value() || !ev.m_batch->m_round.has_value() || ev.m_batch->m_round->m_stream.empty() || 0 == ev.m_batch->m_round->m_frame || (m_profile.m_source == ev.m_batch->m_round->m_stream && m_image_id != ev.m_batch->m_round->m_frame) || ev.m_batch->m_sample != static_cast<uint64_t>(std::get<int64_t>(std::get<_TyValues>(m_image.m_value).at("sample_time_ms").m_value)) || ev.m_batch->m_scope != binding().m_dependencies.m_scope)
			{
				fail("INVALID_FRAME");
				return;
			}
			if (cmd.m_object != ev.m_batch->m_round->m_track || ev.m_batch->m_ttl > m_cfg.m_ttl || values.at("observations") != observations(*ev.m_batch, cmd.m_object, m_profile.m_source) || values.at("unknown_reasons") != unknownReasons(*ev.m_batch))
			{
				fail("INVALID_OUTPUT");
				return;
			}
			m_batch = ev.m_batch;
			if ("OBSERVING" == m_phase)
			{
				bool accepted = m_ports.submit(*m_batch, m_now);
				audit("FRAME", { { "sample", std::to_string(m_batch->m_sample) }, { "id", std::to_string(m_image_id) }, { "accepted", accepted ? "yes" : "no" } }, id);
				if (!accepted && "verify" != m_template)
				{
					fail("MISSING_EVIDENCE");
					return;
				}
				m_phase = "EVIDENCE";
				return;
			}
		}
		++m_index;
		m_phase = "STAGING";
	}
}

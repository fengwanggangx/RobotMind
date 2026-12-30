#include "internal.h"

namespace robotmind::execution
{
	bool Config::valid() const
	{
		return 0 != m_revision && 0 < m_task && m_task <= 30000 && 0 < m_wait && m_wait <= 2000 && m_refresh >= 200 && m_refresh <= 400 && m_refresh < m_ttl && m_ttl <= 1000 && m_refresh < m_verify && m_verify <= 1500 && 0 < m_stop && m_stop <= 1000 && 0 < m_renew && m_renew < m_lease && m_lease <= 30000 && m_extra <= 2 && m_retries <= 1;
	}

	Runtime::Runtime(Ports& ports, ResourceManager& resources, const Config& cfg, const BindingProfile& profile, std::shared_ptr<const CatalogSnapshot> catalog, uint64_t now) : m_ports(ports), m_resources(resources), m_cfg(cfg), m_profile(profile), m_catalog(std::move(catalog)), m_now(now)
	{
		if (!cfg.valid() || nullptr == m_catalog || profile.m_scope != resources.view().m_scope || now > INT64_MAX - 60000)
		{
			throw Error("INVALID_CONFIG", "Invalid execution assembly");
		}
		m_refresh = after(now, cfg.m_refresh);
		m_renew = after(now, cfg.m_renew);
		audit("SESSION", { { "config", std::to_string(cfg.m_revision) }, { "catalog", std::to_string(m_catalog->m_strategies_revision) }, { "profile", std::to_string(profile.m_revision) }, { "world", std::to_string(ports.snapshot(now).m_revision) } });
	}

	bool Runtime::assign(const Authority& grant)
	{
		return nullptr == m_active && !m_latched && !m_shutdown && !m_carry.has_value() && m_ports.assign(grant);
	}

	bool Runtime::resolved() const
	{
		return !m_blocked && !stopping();
	}

	bool Runtime::stopping() const
	{
		return "STOPPING" == m_phase || "REVIEWING" == m_phase;
	}

	uint64_t Runtime::wake() const
	{
		return next();
	}

	ResolutionContext Runtime::capture()
	{
		return context();
	}

	const Config& Runtime::config() const
	{
		return m_cfg;
	}

	Authority Runtime::authority() const
	{
		return m_ports.authority();
	}

	const _TyNames& Runtime::isolated() const
	{
		return m_resources.isolated();
	}

	bool Runtime::busy() const
	{
		return nullptr != m_active && !m_blocked;
	}

	bool Runtime::closed() const
	{
		return m_closed;
	}

	bool Runtime::canSwitch() const
	{
		return nullptr == m_active && !m_latched && !m_shutdown && !m_keep.has_value() && !m_pending.has_value() && m_resources.isolated().empty() && free(m_ports.snapshot(m_now));
	}

	bool Runtime::latched() const
	{
		return m_latched;
	}

	uint64_t Runtime::now() const
	{
		return m_now;
	}

	uint64_t Runtime::stopId() const
	{
		return m_stop_id;
	}

	const _TyNames& Runtime::missing() const
	{
		return m_missing;
	}

	const std::vector<Record>& Runtime::log() const
	{
		return m_log;
	}

	const std::optional<CarryView>& Runtime::carry() const
	{
		return m_carry;
	}

	const StepResult* Runtime::get(const std::string& task, const std::string& step) const
	{
		const auto mIter = m_history.find({ task, step });
		return m_history.end() == mIter ? nullptr : &mIter->second.m_result;
	}

	const StepRequest& Runtime::request() const
	{
		return m_active->m_request.m_step;
	}

	void Runtime::audit(const std::string& type, const _TyInfo& info, uint64_t id)
	{
		Record row{ m_log.size() + 1, m_now, 0, id, type, "", m_carry.has_value() ? m_carry->m_task : "", "", m_stage, info };
		if (nullptr != m_active)
		{
			row.m_trace = m_active->m_request.m_trace;
			row.m_task = request().m_task;
			row.m_step = request().m_step;
			row.m_attempt = m_active->m_result.m_attempt;
		}
		if (0 != id && container::with(m_commands, id))
		{
			const Identity& identity = m_commands.at(id).m_cmd.m_identity;
			row.m_task = identity.m_task;
			row.m_step = identity.m_step;
			row.m_attempt = identity.m_attempt;
			row.m_stage = identity.m_stage;
			row.m_trace = m_history.at({ row.m_task, row.m_step }).m_request.m_trace;
		}
		m_log.push_back(std::move(row));
	}

	Runtime::SkillBudget& Runtime::obligation()
	{
		return m_tasks.at(request().m_task).m_skills[m_aux ? "LocateObject" : request().m_skill];
	}

	std::string Runtime::stageKey() const
	{
		if (m_aux || "LocateObject" == request().m_skill)
		{
			return "locate";
		}
		if ("close" == m_template || "on" == m_template)
		{
			return "engage";
		}
		if ("open" == m_template || "off" == m_template)
		{
			return "PlaceObject" == request().m_skill ? "release" : "prepare";
		}
		return m_template;
	}

	Runtime::StageBudget& Runtime::stageBudget()
	{
		return obligation().m_stages[stageKey()];
	}

	uint64_t Runtime::samples(const std::string& task) const
	{
		const auto mIter = m_tasks.find(task);
		if (m_tasks.end() == mIter)
		{
			return 0;
		}
		const auto skillIter = mIter->second.m_skills.find("LocateObject");
		if (mIter->second.m_skills.end() == skillIter)
		{
			return 0;
		}
		const auto stageIter = skillIter->second.m_stages.find("locate");
		return skillIter->second.m_stages.end() == stageIter ? 0 : stageIter->second.m_samples;
	}

	Result<Unit> Runtime::submit(const Request& req)
	{
		Request normalized = req;
		StepRequest& step = normalized.m_step;
		if ("LocateObject" == step.m_skill)
		{
			step.m_args.try_emplace("r", EntityRef{ "Body", m_profile.m_scope.m_body_id.m_value });
		}
		_TyKey key{ step.m_task, step.m_step };
		const auto mIter = m_history.find(key);
		if (m_history.end() != mIter)
		{
			if (normalized != mIter->second.m_request)
			{
				return Error("IDEMPOTENCY_CONFLICT", "Step content changed");
			}
			audit("STEP_DUPLICATE");
			return Unit{};
		}
		if (m_latched || m_shutdown || nullptr != m_active || (m_carry.has_value() && (m_carry->m_task != step.m_task || "PlaceObject" != step.m_skill || "HELD" != m_carry->m_state)))
		{
			return Error("TASK_BUSY", "Execution unavailable");
		}
		m_auth = m_ports.authority();
		if (req.m_trace.empty() || step.m_task.empty() || step.m_step.empty() || step.m_id.empty() || !container::with(m_catalog->m_skills, step.m_skill))
		{
			return Error("INVALID_ARGUMENT", "Invalid request");
		}
		if (req.m_authority.empty() || req.m_authority != m_auth.m_ref || !allowed(step))
		{
			return Error("PERMISSION_DENIED", "Authority mismatch");
		}
		if (step.m_deadline <= m_now || m_now > INT64_MAX - 60000)
		{
			return Error("DEADLINE_EXCEEDED", "Invalid task deadline");
		}
		TaskBudget& task = m_tasks.try_emplace(step.m_task, std::min(step.m_deadline, after(m_now, m_cfg.m_task)), m_auth.m_object).first->second;
		if (task.m_object != m_auth.m_object)
		{
			return Error("PERMISSION_DENIED", "Task object changed");
		}
		m_task_end = task.m_end;
		if (m_task_end <= m_now)
		{
			return Error("DEADLINE_EXCEEDED", "Task expired");
		}
		SkillBudget& budget = task.m_skills[step.m_skill];
		if (budget.m_started)
		{
			return Error("RETRY_EXHAUSTED", "Physical prefix cannot be replayed");
		}
		budget.m_end = std::min({ budget.m_end, m_task_end, step.m_deadline, after(m_now, m_catalog->m_skills.at(step.m_skill).m_timeout) });
		if (budget.m_end <= m_now)
		{
			return Error("DEADLINE_EXCEEDED", "Skill expired");
		}
		m_active = &m_history.try_emplace(key, Entry{ std::move(normalized), {} }).first->second;
		m_started = m_now;
		m_end = budget.m_end;
		m_stage_end = m_end;
		m_due = m_now;
		m_wait_end = UINT64_MAX == budget.m_wait ? 0 : budget.m_wait;
		m_stage.clear();
		m_template.clear();
		m_root.clear();
		m_read.clear();
		m_resume.clear();
		m_bound.reset();
		m_batch.reset();
		m_window.reset();
		m_sent = false;
		m_aux = false;
		m_contact = false;
		m_canceled = false;

		m_index = 0;
		m_phase = "BINDING";
		m_active->m_result.m_state = "RECEIVED";
		m_active->m_result.m_attempt = 1;
		audit("RECEIVED", { { "skill", request().m_skill }, { "deadline", std::to_string(m_end) } });
		return Unit{};
	}

	bool Runtime::cancel(const std::string& task, const std::string& step)
	{
		if (!busy() || task != request().m_task || step != request().m_step)
		{
			return false;
		}
		m_control = "CANCEL_REQUESTED";
		return true;
	}

	void Runtime::stop()
	{
		m_control = "STOP_REQUESTED";
		tick(m_now);
	}

	void Runtime::shutdown()
	{
		m_shutdown = true;
		stop();
	}

	void Runtime::renew()
	{
		m_renew = after(m_now, m_cfg.m_renew);
		for (std::optional<Lease>* lease : { &m_step, &m_keep })
		{
			if (!lease->has_value())
			{
				continue;
			}
			if (!m_ports.renewAllowed() || !m_resources.renew(**lease, m_cfg.m_lease))
			{
				halt("STALE_LEASE");
				return;
			}
			audit("RENEW", { { "lease", receipt(**lease) } });
		}
		if (m_keep.has_value())
		{
			m_carry->m_until = m_keep->m_until;
			++m_carry->m_revision;
		}
	}

	bool Runtime::free(const WorldSnapshot& view) const
	{
		return Truth::True == view.find({ "Ready" }).truth() && (view.m_config->m_tools.empty() || Truth::True == view.find({ "CarryFree" }).truth());
	}

	void Runtime::supervise()
	{
		if (m_latched)
		{
			return;
		}
		if ((m_step.has_value() && !m_resources.valid(*m_step)) || (m_keep.has_value() && !m_resources.valid(*m_keep)))
		{
			halt("STALE_LEASE");
			return;
		}
		if (m_carry.has_value() && m_now >= m_task_end)
		{
			halt("DEADLINE_EXCEEDED");
			return;
		}
		if (!m_sent && !m_carry.has_value())
		{
			return;
		}
		WorldSnapshot view = m_ports.snapshot(m_now);
		_TyQuery frame = m_ports.frame(m_now);
		if (m_ports.authority().m_revision != m_auth.m_revision)
		{
			halt("PERMISSION_DENIED");
			return;
		}
		if ((m_sent && (!healthy(frame, binding().m_roles) || !healthy(frame, binding().m_witness))) || (m_carry.has_value() && !healthy(frame, m_carry->m_roles)))
		{
			halt("DEVICE_LOST");
			return;
		}
		if (Truth::True != view.find({ "Ready" }).truth() || (m_sent && !holds(view, skill().m_hold)))
		{
			halt("HOLD_LOST");
			return;
		}
		// During Move the pose pair is invalidated. Independent contact,
		// occupancy and identity channels must still be live, including lift.
		bool lifting = "lift" == m_template || ("verify" == m_template && m_contact);
		if (m_carry.has_value() && ("HELD" == m_carry->m_state || lifting))
		{
			if (Truth::True != view.find({ "IdentityConsistent" }).truth() || Truth::True != view.find({ "engaged", m_carry->m_tool }).truth() || Truth::True != view.find({ "occupied" }).truth() || (!m_sent && Truth::True != view.find({ "Holding" }).truth()))
			{
				halt("HOLD_LOST");
			}
		}
	}

	uint64_t Runtime::next() const
	{
		uint64_t at = m_ports.wake();
		if (!m_control.empty())
		{
			return m_now;
		}
		if (m_latched)
		{
			if ("REVIEWING" == m_phase)
			{
				return std::min(at, m_due);
			}
			return "STOPPING" == m_phase ? std::min(at, m_stop_end) : at;
		}
		at = std::min({ at, m_renew, m_refresh });
		if (m_carry.has_value())
		{
			at = std::min(at, m_task_end);
		}
		if (busy())
		{
			at = std::min({ at, m_due, m_stage_end });
		}
		if (m_sent || m_keep.has_value())
		{
			WorldSnapshot view = m_ports.snapshot(m_now);
			if (view.m_next.has_value())
			{
				at = std::min(at, *view.m_next);
			}
		}
		return at;
	}

	void Runtime::tick(uint64_t until)
	{
		if (until < m_now || until > INT64_MAX - 60000)
		{
			throw Error("INVALID_TIME", "Invalid tick");
		}
		do
		{
			m_now = std::min(until, std::max(m_now, next()));
			Events events = m_ports.poll(m_now);
			if (!events.m_control.empty())
			{
				m_control = events.m_control;
			}
			if (events.m_replies.size() > 64)
			{
				m_control = "QUEUE_OVERFLOW";
			}
			if (!m_control.empty())
			{
				std::string code = std::exchange(m_control, {});
				if ("CANCEL_REQUESTED" == code && !m_carry.has_value() && 0 == m_inflight && !m_pending.has_value() && !m_sent)
				{
					m_canceled = true;
					fail(code);
				}
				else
				{
					halt(code);
				}
			}
			m_resources.advance(m_now);
			try
			{
				if (!m_latched)
				{
					if ("WAIT_RESOURCE" == m_phase && m_version != m_resources.view().m_revision)
					{
						m_due = m_now;
					}
					if (m_now >= m_refresh)
					{
						m_ports.refresh(m_now, m_keep.has_value() && !busy());
						m_refresh = after(m_now, m_cfg.m_refresh);
						audit("REFRESH", { { "revision", std::to_string(m_ports.snapshot(m_now).m_revision) } });
					}
					if (m_now >= m_renew)
					{
						renew();
					}
					if (!m_latched && busy() && m_now >= m_stage_end)
					{
						fail(0 != m_inflight ? "COMMAND_TIMEOUT" : "DEADLINE_EXCEEDED");
					}
					supervise();
				}
				if ("STOPPING" == m_phase && m_now >= m_stop_end)
				{
					audit("STOP_UNCONFIRMED", { { "missing", names(m_missing) } });
					if (nullptr != m_active)
					{
						m_active->m_result.m_errors.emplace_back("STOP_UNCONFIRMED", "Missing acknowledgments", names(m_missing));
					}
					finish("BLOCKED");
				}
				for (const auto& ack : events.m_acks)
				{
					accept(ack);
				}
				for (const auto& ev : events.m_replies)
				{
					consume(ev);
				}
				if ("REVIEWING" == m_phase && m_now >= m_due)
				{
					recover();
				}
				if (busy() && !m_latched && m_now >= m_due)
				{
					advance();
				}
			}
			catch (const Error& err)
			{
				audit("ERROR", { { "code", err.m_code }, { "path", err.m_path } });
				fail(err.m_code);
			}
			catch (const std::exception& err)
			{
				audit("ERROR", { { "code", "INTERNAL_ERROR" }, { "message", err.what() } });
				halt("INTERNAL_ERROR");
			}
		} while (m_now < until || next() <= m_now);
	}

	void Runtime::fail(const std::string& code)
	{
		if (m_latched)
		{
			if ("STOPPING" == m_phase || "REVIEWING" == m_phase)
			{
				finish("BLOCKED");
			}
			return;
		}
		if (m_carry.has_value() || m_pending.has_value() || 0 != m_inflight)
		{
			halt(code);
			return;
		}
		m_root = code;
		audit("RECOVERING", { { "code", code } });
		finish(m_canceled ? "CANCELED" : "FAILED");
	}

	void Runtime::halt(const std::string& code)
	{
		if (m_latched)
		{
			return;
		}
		m_root = code;
		m_canceled = "CANCEL_REQUESTED" == code;
		m_latched = true;
		m_phase = "STOPPING";
		m_stop_at = m_now;
		m_stop_end = after(m_now, m_cfg.m_stop);
		m_stop_id = after(m_stop_id, 1);
		m_targets.clear();
		if (nullptr != m_active)
		{
			m_active->m_result.m_state = m_phase;
		}
		if (0 != m_inflight)
		{
			Ticket& ticket = m_commands.at(m_inflight);
			ticket.m_closed = true;
			// A raw terminal event may have failed its contract checks.
			// Only accepted outcomes may be replayed as a successful completion.
			ticket.m_last.reset();
			m_ports.cancel(ticket.m_cmd.m_identity);
			audit("CANCEL", {}, m_inflight);
			if (ticket.m_cmd.m_effect.has_value())
			{
				m_active->m_result.m_impact = "UNKNOWN";
			}
			m_inflight = 0;
		}
		for (const std::optional<Lease>* lease : { &m_step, &m_keep })
		{
			if (lease->has_value())
			{
				m_resources.isolate(**lease);
			}
		}
		if (m_carry.has_value() && ("HELD" != m_carry->m_state || "DEVICE_LOST" == code || "HOLD_LOST" == code || m_pending.has_value()))
		{
			m_carry->m_state = "UNCERTAIN";
			audit("UNCERTAIN");
		}
		if (m_bound.has_value())
		{
			for (const auto& [role, handle] : binding().m_roles)
			{
				m_targets.insert(endpoint(handle));
			}
		}
		if (m_carry.has_value())
		{
			for (const auto& [role, handle] : m_carry->m_roles)
			{
				m_targets.insert(endpoint(handle));
			}
		}
		m_targets.insert("body");
		m_missing = m_targets;
		audit("STOP", { { "stop", std::to_string(m_stop_id) }, { "reason", code }, { "targets", names(m_targets) }, { "isolated", names(m_resources.isolated()) } });
		m_ports.stop(m_stop_id, m_targets, m_now);
	}

	void Runtime::accept(const StopAck& ev)
	{
		if ("STOPPING" != m_phase || ev.m_stop != m_stop_id || ev.m_scope != m_profile.m_scope || !ev.m_still || ev.m_sample < m_stop_at || ev.m_sample > m_now || 0 == m_missing.erase(ev.m_target))
		{
			audit("IGNORED_ACK");
			return;
		}
		audit("STILL", { { "target", ev.m_target } });
		if (m_missing.empty())
		{
			if (m_pending.has_value())
			{
				openWindow();
			}
			m_phase = "REVIEWING";
			m_due = after(m_now, 1);
		}
	}

	void Runtime::recover()
	{
		m_ports.refresh(m_now, true);
		WorldSnapshot view = m_ports.snapshot(m_now);
		const Fact& proof = view.find({ view.m_config->m_tools.empty() ? "Ready" : "CarryFree" });
		bool fresh = !proof.m_evidence.empty() && std::all_of(proof.m_evidence.begin(), proof.m_evidence.end(), [&](const Evidence& ev)
		{
			return ev.m_sample > m_stop_at;
		});
		audit("STOP_REVIEW", { { "world", std::to_string(view.m_revision) }, { "fresh", fresh ? "yes" : "no" } });
		if (m_carry.has_value() || !fresh || !free(view) || "STALE_LEASE" == m_root || "QUEUE_OVERFLOW" == m_root)
		{
			finish("BLOCKED");
			return;
		}
		if (m_step.has_value())
		{
			m_resources.settle(*m_step, false);
			m_step.reset();
		}
		finish(m_canceled ? "CANCELED" : "FAILED");
	}

	bool Runtime::review(uint64_t id, const std::string& authority, bool takeover)
	{
		if (!m_blocked || id != m_stop_id || !m_missing.empty() || !m_ports.review(id, authority, takeover, m_now))
		{
			return false;
		}
		if (!takeover && !free(m_ports.snapshot(m_now)))
		{
			return false;
		}
		audit("REVIEW", { { "stop", std::to_string(id) }, { "action", takeover ? "takeover" : "clear" } });
		if (m_step.has_value())
		{
			m_resources.settle(*m_step, takeover);
			m_step.reset();
		}
		if (m_keep.has_value())
		{
			m_resources.settle(*m_keep, takeover);
			m_keep.reset();
		}
		m_carry.reset();
		m_blocked = false;
		finish(m_canceled ? "CANCELED" : "FAILED");
		return true;
	}

	bool Runtime::reset(uint64_t id, const std::string& authority)
	{
		if (m_shutdown || !m_latched || "REVIEWING" == m_phase || id != m_stop_id || m_blocked || !m_missing.empty() || !m_resources.isolated().empty() || !m_ports.reset(id, authority, m_now) || !free(m_ports.snapshot(m_now)))
		{
			return false;
		}
		m_latched = false;
		m_control.clear();
		m_refresh = after(m_now, m_cfg.m_refresh);
		m_renew = after(m_now, m_cfg.m_renew);
		audit("RESET");
		return true;
	}

	void Runtime::finish(const std::string& state)
	{
		m_phase = state;
		m_blocked = "BLOCKED" == state;
		if (!m_blocked && m_step.has_value())
		{
			if (!m_resources.release(*m_step))
			{
				halt("STALE_LEASE");
				return;
			}
			audit("RELEASE", { { "lease", receipt(*m_step) } });
			m_step.reset();
		}
		_TyNames retained;
		if (m_carry.has_value())
		{
			retained = m_carry->m_retained;
		}
		if (nullptr != m_active)
		{
			StepResult& out = m_active->m_result;
			out.m_state = state;
			out.m_finished = m_now;
			if (out.m_code.empty() && !m_root.empty())
			{
				out.m_code = m_root;
				out.m_errors.insert(out.m_errors.begin(), Error(m_root, "Execution interrupted", m_stage, request().m_id));
			}
			out.m_hint = m_blocked ? "REVIEW" : m_latched       ? "RESET"
			                                : "FAILED" == state ? "NEED_REPLAN"
			                                                    : "";
			out.m_carry = m_carry.has_value() ? m_carry->m_state : "CLEARED";
			out.m_retained = retained;
			out.m_isolated = m_resources.isolated();
		}
		audit(state, { { "impact", nullptr != m_active ? m_active->m_result.m_impact : "NONE" }, { "carry", m_carry.has_value() ? m_carry->m_state : "CLEARED" }, { "reason", m_root }, { "retained", names(retained) }, { "isolated", names(m_resources.isolated()) } });
		if (!m_blocked)
		{
			m_active = nullptr;
			m_sent = false;
			m_bound.reset();
			m_stage.clear();
			m_template.clear();
			if (m_shutdown && !m_closed && m_resources.isolated().empty())
			{
				m_ports.close(m_now);
				m_closed = true;
				audit("CLOSED");
			}
		}
	}
}

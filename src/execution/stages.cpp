#include "internal.h"

namespace robotmind::execution
{
	const SkillSpec& Runtime::skill() const
	{
		return m_catalog->m_skills.at(m_aux ? "LocateObject" : request().m_skill);
	}

	const CombinationReport& Runtime::binding() const
	{
		return m_bound->m_binding;
	}

	const StrategySpec& Runtime::method() const
	{
		return m_catalog->m_strategies.at(binding().m_strategy);
	}

	ResolutionContext Runtime::context()
	{
		ResolutionContext ctx{ m_ports.frame(m_now), m_ports.resolver(), m_ports.snapshot(m_now), m_catalog, m_profile, m_resources.view(), m_carry };
		if (nullptr == ctx.m_frame || nullptr == ctx.m_resolver)
		{
			throw Error("INVALID_CONFIG", "Missing resolution port");
		}
		return ctx;
	}

	void Runtime::advance()
	{
		m_active->m_result.m_state = m_phase;
		if ("BINDING" == m_phase || "WAIT_RESOURCE" == m_phase)
		{
			bind();
		}
		else if ("RECHECKING" == m_phase)
		{
			recheck();
		}
		else if ("STAGING" == m_phase)
		{
			stage();
		}
		else if ("OBSERVING" == m_phase)
		{
			dispatch(m_read);
		}
		else if ("EVIDENCE" == m_phase)
		{
			evidence();
		}
		else
		{
			fail("INVALID_PHASE");
		}
	}

	void Runtime::waitResource(uint64_t revision)
	{
		SkillBudget& budget = obligation();
		budget.m_wait = std::min({ budget.m_wait, budget.m_end, after(m_now, m_cfg.m_wait) });
		m_wait_end = budget.m_wait;
		if (m_wait_end <= m_now)
		{
			fail("RESOURCE_BUSY");
			return;
		}
		m_due = std::min(m_wait_end, after(m_now, m_cfg.m_refresh));
		m_phase = "WAIT_RESOURCE";
		m_version = revision;
	}

	void Runtime::bind()
	{
		if (0 != m_wait_end && m_now >= m_wait_end)
		{
			fail("RESOURCE_BUSY");
			return;
		}
		if ("WAIT_RESOURCE" == m_phase && m_version == m_resources.view().m_revision)
		{
			m_due = m_wait_end;
			return;
		}
		ResolutionContext ctx = context();
		StepRequest req = request();
		if (m_aux)
		{
			req.m_skill = "LocateObject";
			req.m_version = 1;
			req.m_destination.reset();
			req.m_args.erase("s");
			req.m_args.erase("z");
			req.m_args.try_emplace("r", EntityRef{ "Body", m_profile.m_scope.m_body_id.m_value });
		}
		Decision out = take(ctx.m_resolver->bind(req, ctx));
		const StrategyReport& report = out.m_report;
		audit("BIND", { { "status", report.m_status }, { "reason", report.m_reason }, { "world", std::to_string(report.m_world_revision) }, { "registry", std::to_string(report.m_registry_revision) } });
		for (const auto& row : report.m_combinations)
		{
			audit("CANDIDATE", { { "method", row.m_strategy }, { "status", row.m_status }, { "reason", row.m_failures.empty() ? "" : row.m_failures.front() } });
		}
		if (!out.m_bound.has_value())
		{
			if ("WAIT_RESOURCE" == report.m_status)
			{
				waitResource(ctx.m_resources.m_revision);
				return;
			}
			if ("NEED_OBSERVATION" == report.m_status)
			{
				if (m_aux || samples(request().m_task) > m_cfg.m_extra)
				{
					fail("MISSING_EVIDENCE");
					return;
				}
				m_aux = true;
				SkillBudget& budget = obligation();
				budget.m_end = std::min({ budget.m_end, m_end, after(m_now, skill().m_timeout) });
				m_stage_end = budget.m_end;
				if (m_stage_end <= m_now)
				{
					fail("DEADLINE_EXCEEDED");
					return;
				}
				m_phase = "BINDING";
				return;
			}
			fail(m_aux ? "MISSING_EVIDENCE" : report.m_reason.empty() ? report.m_status
			                                                          : report.m_reason);
			return;
		}
		m_bound.emplace(*out.m_bound);
		m_active->m_result.m_method = binding().m_strategy;
		audit("ACQUIRING", { { "strategy", binding().m_strategy }, { "reuse", names(binding().m_reuse) }, { "retain", names(binding().m_retain) } });
		Result<Lease> lease = m_resources.acquire(req.m_task, "step/" + req.m_step, binding().m_acquire, m_cfg.m_lease, m_keep.has_value() ? &*m_keep : nullptr);
		if (!lease.ok())
		{
			if ("RESOURCE_BUSY" != lease.error().m_code)
			{
				fail(lease.error().m_code);
				return;
			}
			waitResource(ctx.m_resources.m_revision);
			return;
		}
		m_step = std::move(lease).value();
		audit("ACQUIRED", { { "lease", receipt(*m_step) } });
		m_phase = "RECHECKING";
	}

	void Runtime::recheck()
	{
		ResolutionContext ctx = context();
		ctx.m_resources = take(m_resources.project(*m_step, binding().m_acquire));
		RecheckReport result = take(ctx.m_resolver->revalidate(*m_bound, ctx));
		audit("RECHECK", { { "status", result.m_status } });
		if ("VALID" != result.m_status)
		{
			if (!m_resources.release(*m_step))
			{
				halt("STALE_LEASE");
				return;
			}
			m_step.reset();
			m_bound.reset();
			if (m_keep.has_value())
			{
				fail(result.m_status);
				return;
			}
			m_phase = "BINDING";
			m_due = after(m_now, 1);
			return;
		}
		m_index = 0;
		m_phase = "STAGING";
		m_wait_end = 0;
	}

	void Runtime::transfer()
	{
		std::string id = "carry/" + m_step->m_id;
		m_keep = take(m_resources.transfer(*m_step, binding().m_retain, id));
		m_carry = CarryView{ id, request().m_task, request().m_args.at("o").m_id, "PENDING", binding().m_tool, binding().m_tcp, m_keep->m_id, m_profile.m_scope, 1, binding().m_calibration, m_keep->m_until, binding().m_roles, binding().m_retain };
		m_carry->m_roles.insert(binding().m_witness.begin(), binding().m_witness.end());
		audit("PENDING", { { "lease", receipt(*m_keep) }, { "remaining", receipt(*m_step) }, { "tool", binding().m_tool } });
	}

	void Runtime::stage()
	{
		const Stage& spec = method().m_stages.at(m_index);
		m_stage = spec.m_id;
		m_template = spec.m_template;
		m_stage_end = std::min(obligation().m_end, after(m_now, spec.m_timeout));
		audit("STAGE", { { "deadline", std::to_string(m_stage_end) }, { "failure", spec.m_failure } });
		if (!spec.m_role.empty())
		{
			if ("close" == m_template || "on" == m_template)
			{
				transfer();
			}
			dispatch(spec.m_role);
			return;
		}
		if ("verify" == m_template)
		{
			m_stage_end = std::min(m_stage_end, m_window->m_deadline);
			observe();
			return;
		}
		if ("submit_verify" == m_template)
		{
			if (!m_batch.has_value() || !m_ports.submit(*m_batch, m_now))
			{
				fail("MISSING_EVIDENCE");
				return;
			}
			evidence();
			return;
		}
		if ("to_world" == m_template)
		{
			if (!m_batch.has_value() || m_batch->m_scope != m_bound->m_binding.m_dependencies.m_scope)
			{
				fail("INVALID_FRAME");
				return;
			}
		}
		else if (!m_contact)
		{
			fail("NO_CONTACT");
			return;
		}
		++m_index;
	}

	void Runtime::openWindow()
	{
		uint64_t end = after(m_now, m_cfg.m_verify);
		if (!m_latched)
		{
			end = std::min(end, m_end);
		}
		m_window = m_ports.open(*m_pending, m_now, end);
		audit("WINDOW", { { "token", std::to_string(m_pending->m_id) }, { "after", std::to_string(m_now) }, { "deadline", std::to_string(end) } });
		m_pending.reset();
	}

	void Runtime::observe()
	{
		m_phase = "OBSERVING";
		m_read = "capture";

		m_due = after(m_now, 5);
	}

	void Runtime::evidence()
	{
		WorldSnapshot view = m_ports.snapshot(m_now);
		bool locate = "LocateObject" == skill().m_id;
		bool final = locate || "verify" == m_template;
		bool passed = false;
		if (final)
		{
			Condition post{ "all", "post" };
			post.m_children = skill().m_post;
			post.m_parameters = skill().m_parameters;
			VerificationReport proof;
			if (locate)
			{
				proof.m_evaluation = take(evaluate(post, m_bound->m_request.m_args, view, m_started));
				proof.m_status = Truth::True == proof.m_evaluation.m_root.m_truth ? "VERIFIED" : "WAITING";
			}
			else
			{
				proof = m_ports.verify(*m_window, post, request().m_args, m_now);
			}
			audit("VERIFY", { { "status", proof.m_status }, { "world", std::to_string(view.m_revision) }, { "missing", names(proof.m_evaluation.m_missing) }, { "clauses", std::to_string(proof.m_evaluation.m_root.m_children.size()) } });
			for (const auto& clause : proof.m_evaluation.m_root.m_children)
			{
				audit("CLAUSE", { { "path", clause.m_path }, { "op", clause.m_op }, { "truth", Truth::True == clause.m_truth ? "TRUE" : Truth::False == clause.m_truth ? "FALSE"
				                                                                                                                                                       : "UNKNOWN" },
				                    { "reason", clause.m_reason } });
			}
			passed = "VERIFIED" == proof.m_status;
			bool contradicted = "CONTRADICTED" == proof.m_status;
			StepResult& result = m_active->m_result;
			result.m_verified_step = request().m_step;
			result.m_verified_world = view.m_revision;
			result.m_after = locate ? m_started : m_window->m_after;
			result.m_deadline = locate ? m_end : m_window->m_deadline;
			result.m_proof = std::move(proof);
			if (contradicted)
			{
				fail("POST_FAILED");
				return;
			}
			if (passed)
			{
				complete();
				return;
			}
		}
		else if ("transfer" == m_template || "lower" == m_template)
		{
			passed = holds(view, skill().m_pre);
		}
		else if ("close" == m_template || "on" == m_template)
		{
			if (!m_contact)
			{
				if (free(view) && Truth::True == view.find({ "SupportedBy", request().m_args.at("s").m_id }).truth())
				{
					audit("CLEARED");
					if (!m_resources.release(*m_keep))
					{
						halt("STALE_LEASE");
						return;
					}
					m_keep.reset();
					m_carry.reset();
				}
				fail("NO_CONTACT");
				return;
			}
			passed = Truth::True == view.find({ "engaged", binding().m_tool }).truth() && Truth::True == view.find({ "occupied" }).truth();
		}
		else if ("PlaceObject" == request().m_skill)
		{
			const std::string& zone = request().m_args.at("z").m_id;
			passed = free(view) && Truth::True == view.find({ "At", zone }).truth() && Truth::True == view.find({ "SupportedBy", view.m_config->m_zones.at(zone).m_surface }).truth();
		}
		else
		{
			passed = holds(view, skill().m_pre);
		}
		if (!passed)
		{
			uint64_t used = stageBudget().m_samples;
			if (used > m_cfg.m_extra)
			{
				fail("MISSING_EVIDENCE");
				return;
			}

			audit("SUPPLEMENT", { { "count", std::to_string(used) } });
			m_due = after(m_now, m_cfg.m_refresh);
			m_read = "capture";
			m_phase = "OBSERVING";
			return;
		}

		if ("RETRY" == m_resume)
		{
			dispatch(method().m_stages.at(m_index).m_role);
			m_resume.clear();
			return;
		}
		++m_index;
		m_phase = "STAGING";
	}

	void Runtime::complete()
	{
		WorldSnapshot view = m_ports.snapshot(m_now);
		if (!holds(view, skill().m_hold) || !m_resources.valid(*m_step) || 0 != m_inflight || m_pending.has_value())
		{
			halt("HOLD_LOST");
			return;
		}
		if (m_aux)
		{
			if (!m_resources.release(*m_step))
			{
				halt("STALE_LEASE");
				return;
			}
			m_step.reset();
			m_bound.reset();
			m_aux = false;
			m_sent = false;
			m_phase = "BINDING";
			m_stage_end = m_end;
			m_stage.clear();
			m_template.clear();
			m_active->m_result.m_proof.reset();
			return;
		}
		audit("FINALIZING");
		if ("PickUp" == request().m_skill)
		{
			m_carry->m_state = "HELD";
			++m_carry->m_revision;
			audit("HELD", { { "lease", receipt(*m_keep) }, { "tool", m_carry->m_tool } });
		}
		else if ("PlaceObject" == request().m_skill)
		{
			if (!m_resources.release(*m_keep))
			{
				halt("STALE_LEASE");
				return;
			}
			audit("CLEARED", { { "lease", receipt(*m_keep) } });
			m_keep.reset();
			m_carry.reset();
		}
		const std::optional<Condition>& goal = m_active->m_request.m_goal;
		if (goal.has_value())
		{
			Result<Evaluation> result = evaluate(*goal, request().m_args, view);
			m_active->m_result.m_goal = result.ok() ? result.value().m_root.m_truth : Truth::Unknown;
		}
		finish("SUCCEEDED");
	}
}

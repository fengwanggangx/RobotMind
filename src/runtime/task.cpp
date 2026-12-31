#include <robotmind/runtime/task.h>

namespace robotmind::task
{
	using namespace planning;
	using namespace strategy;
	using namespace world;
	using namespace execution;

	TaskManager::TaskManager(Runtime& runtime, const Principal& principal, const Budget& budget) : m_runtime(runtime), m_principal(principal), m_budget(budget)
	{
		if (principal.m_id.empty() || 0 == budget.m_slice || budget.m_nodes > 128 || budget.m_depth > 8 || budget.m_replans > 2)
		{
			throw Error("INVALID_CONFIG", "Invalid task settings");
		}
	}

	bool TaskManager::busy() const
	{
		return nullptr != m_active;
	}

	const View* TaskManager::get(const std::string& id) const
	{
		const auto mIter = m_tasks.find(id);
		return m_tasks.end() == mIter ? nullptr : &mIter->second.m_view;
	}

	Result<std::vector<Event>> TaskManager::subscribe(const std::string& id, uint64_t after) const
	{
		const View* view = get(id);
		if (nullptr == view || after > view->m_events.size())
		{
			return Error("RESYNC_REQUIRED", "Unknown cursor");
		}
		return std::vector<Event>(view->m_events.begin() + after, view->m_events.end());
	}

	void TaskManager::event(const std::string& type, const std::string& detail)
	{
		View& v = m_active->m_view;
		v.m_events.push_back({ v.m_events.size() + 1, m_runtime.now(), v.m_plan, type, detail, v.m_step, m_runtime.log().size() });
	}

	Result<std::string> TaskManager::submit(const std::string& json, const std::string& key)
	{
		if (key.empty() || key.size() > 128)
		{
			return Error("INVALID_ARGUMENT", "Invalid key");
		}
		Result<Goal> parsed = parseGoal(json);
		if (!parsed.ok())
		{
			return parsed.error();
		}
		Goal goal = std::move(parsed).value();
		const auto found = m_keys.find(key);
		if (m_keys.end() != found)
		{
			if (goal != m_tasks.at(found->second).m_request)
			{
				return Error("IDEMPOTENCY_CONFLICT", "Changed request");
			}
			return found->second;
		}
		if (busy() || m_runtime.busy() || m_runtime.latched() || m_runtime.closed() || m_runtime.carry().has_value() || !m_runtime.isolated().empty())
		{
			return Error("TASK_BUSY", "Task slot unavailable");
		}
		if (m_tasks.size() >= m_budget.m_capacity)
		{
			return Error("CAPACITY", "Session full");
		}
		Authority grant = m_runtime.authority();
		if (m_principal.m_authority != grant.m_ref || !container::with(m_principal.m_objects, goal.m_object))
		{
			return Error("PERMISSION_DENIED", "Object denied");
		}
		uint64_t now = m_runtime.now();
		if (now > INT64_MAX - 60000 || goal.m_timeout > m_runtime.config().m_task)
		{
			return Error("INVALID_ARGUMENT", "Deadline");
		}
		std::string id = "t" + std::to_string(m_tasks.size() + 1);
		m_keys.emplace(key, id);
		m_active = &m_tasks[id];
		m_active->m_request = goal;
		View& v = m_active->m_view;
		v.m_id = id;
		v.m_state = "RECEIVED";
		v.m_created = now;
		v.m_deadline = now + goal.m_timeout;
		event("TASK_RECEIVED", goal.m_kind);
		ResolutionContext ctx = m_runtime.capture();
		if (goal.m_object != ctx.m_world.m_config->m_object || (!goal.m_zone.empty() && !container::with(ctx.m_world.m_config->m_zones, goal.m_zone)))
		{
			finish("REJECTED", "TARGET_NOT_FOUND");
			return id;
		}
		if (!goal.m_zone.empty() && (!container::with(goal.m_zones, goal.m_zone) || !container::with(m_principal.m_zones, goal.m_zone) || !container::with(grant.m_zones, goal.m_zone)))
		{
			finish("REJECTED", "PERMISSION_DENIED");
			return id;
		}
		for (const auto& surface : goal.m_surfaces)
		{
			if (!container::with(ctx.m_world.m_config->m_surfaces, surface))
			{
				finish("REJECTED", "TARGET_NOT_FOUND");
				return id;
			}
		}
		std::erase_if(goal.m_surfaces, [&](const std::string& s)
		{
			return !container::with(m_principal.m_surfaces, s) || !container::with(ctx.m_world.m_config->m_surfaces, s);
		});
		goal.m_motion = goal.m_motion && m_principal.m_motion && !goal.m_surfaces.empty();
		grant.m_task = id;
		if (!m_runtime.assign(grant))
		{
			finish("REJECTED", "PERMISSION_DENIED");
			return id;
		}
		m_active->m_goal = std::move(goal);
		v.m_state = "PLANNING";
		v.m_plan = 1;
		return id;
	}

	Result<bool> TaskManager::cancel(const std::string& id)
	{
		if (nullptr == get(id))
		{
			return Error("NOT_FOUND", "Unknown task");
		}
		if (!busy() || id != m_active->m_view.m_id)
		{
			return Error("ALREADY_TERMINAL", "Task finished");
		}
		Task& task = *m_active;
		if (!task.m_cancel && "BLOCKED" != task.m_view.m_state)
		{
			task.m_cancel = true;
			task.m_view.m_state = "CANCELING";
			event("CANCEL_REQUESTED");
			if (m_runtime.busy())
			{
				m_runtime.cancel(id, task.m_view.m_step);
			}
		}
		return true;
	}

	void TaskManager::finish(const std::string& state, const std::string& reason)
	{
		Task& task = *m_active;
		View& v = task.m_view;
		if (task.m_root.empty())
		{
			task.m_root = reason;
		}
		if (m_runtime.carry().has_value() && !m_runtime.latched())
		{
			task.m_stop = true;
			m_runtime.stop();
			return;
		}
		if (m_runtime.stopping())
		{
			return;
		}
		v.m_isolated = m_runtime.isolated();
		if (m_runtime.carry().has_value() || !m_runtime.missing().empty() || (!v.m_isolated.empty() && !task.m_stop))
		{
			v.m_state = "BLOCKED";
			v.m_code = task.m_root;
			event("BLOCKED", v.m_code);
			return;
		}
		v.m_state = state;
		v.m_code = task.m_root;
		event("TASK_TERMINAL", state + " " + v.m_code);
		m_active = nullptr;
	}

	void TaskManager::replan(const std::string& reason)
	{
		Task& task = *m_active;
		View& v = task.m_view;
		event("PLAN_RETIRED", reason);
		if (v.m_replans >= m_budget.m_replans)
		{
			finish("FAILED", "SEARCH_LIMIT");
			return;
		}
		++v.m_replans;
		++v.m_plan;
		v.m_nodes = 0;
		v.m_state = "REPLANNING";
		v.m_retired.push_back(std::move(v.m_current));
		v.m_current = {};
		task.m_cursor = 0;
		task.m_search.reset();
		event("REPLAN_STARTED", reason);
	}

	void TaskManager::issue(StepRequest step)
	{
		Task& task = *m_active;
		View& v = task.m_view;
		step.m_step = "s" + std::to_string(++task.m_next);
		step.m_id = v.m_id + "." + step.m_step;
		step.m_task = v.m_id;
		step.m_deadline = v.m_deadline;
		Result<Unit> result = m_runtime.submit({ step, v.m_id, m_principal.m_authority, {} });
		if (!result.ok())
		{
			finish("FAILED", result.error().m_code);
			return;
		}
		v.m_step = step.m_step;
		v.m_state = task.m_observing ? "WAITING" : "RUNNING";
		event("STEP_SUBMITTED", step.m_step + " " + step.m_skill);
	}

	void TaskManager::advance()
	{
		Task& task = *m_active;
		View& v = task.m_view;
		uint64_t now = m_runtime.now();
		if ("BLOCKED" == v.m_state)
		{
			if (!m_runtime.carry().has_value() && m_runtime.missing().empty() && m_runtime.resolved())
			{
				task.m_stop = true;
				finish(task.m_cancel ? "CANCELED" : "FAILED", v.m_code);
			}
			return;
		}
		if (m_runtime.busy() || m_runtime.stopping())
		{
			return;
		}
		if (!v.m_step.empty())
		{
			const StepResult& step = *m_runtime.get(v.m_id, v.m_step);
			v.m_history.push_back(step);
			if ("NONE" != step.m_impact)
			{
				v.m_impact = step.m_impact;
			}
			event("SUCCEEDED" == step.m_state ? "STEP_VERIFIED" : "STEP_FAILED", v.m_step + " " + step.m_method + " " + step.m_code);
			v.m_step.clear();
			if ("BLOCKED" == step.m_state)
			{
				task.m_cancel = "CANCEL_REQUESTED" == step.m_code;
				task.m_root = step.m_code;
				v.m_state = "BLOCKED";
				v.m_code = step.m_code;
				v.m_isolated = step.m_isolated;
				event("BLOCKED", step.m_code);
				return;
			}
			if ("SUCCEEDED" != step.m_state)
			{
				if ("CANCELED" == step.m_state || task.m_cancel || m_runtime.latched())
				{
					finish("CANCELED" == step.m_state || task.m_cancel ? "CANCELED" : "FAILED", step.m_code);
					return;
				}
				task.m_failed = true;
			}
			if (!task.m_observing)
			{
				++task.m_cursor;
				if (!task.m_failed && m_runtime.carry().has_value())
				{
					event("CARRY_RETAINED");
					return;
				}
			}
			else
			{
				task.m_observing = false;
			}
		}
		if (task.m_cancel || task.m_stop || now >= v.m_deadline || m_runtime.latched())
		{
			finish(task.m_cancel ? "CANCELED" : "FAILED", task.m_cancel ? "CANCEL_REQUESTED" : now >= v.m_deadline ? "DEADLINE_EXCEEDED"
			                                                                                                       : "STOP_LATCHED");
			return;
		}
		ResolutionContext frame = m_runtime.capture();
		const WorldSnapshot& world = frame.m_world;
		const Goal& goal = task.m_goal;
		std::optional<uint64_t> after;
		if ("locate" == goal.m_kind && !v.m_history.empty())
		{
			after = v.m_history.back().m_after;
		}
		Result<Evaluation> actual = evaluate(goal.m_condition, bindings(goal, world), world, after);
		if (!actual.ok())
		{
			finish("REJECTED", actual.error().m_code);
			return;
		}
		v.m_goal = std::move(actual).value();
		Truth truth = v.m_goal.m_root.m_truth;
		event("GOAL_EVALUATED", std::to_string(world.m_revision) + " " + (Truth::True == truth ? "TRUE" : Truth::False == truth ? "FALSE"
		                                                                                                                        : "UNKNOWN"));
		if (Truth::True == truth && !(after.has_value() && task.m_failed) && !frame.m_carry.has_value() && m_runtime.canSwitch() && m_runtime.isolated().empty())
		{
			for (size_t i = task.m_cursor; i < v.m_current.m_steps.size(); ++i)
			{
				event("SKIPPED", v.m_current.m_steps[i].m_skill);
			}
			finish("SUCCEEDED", "");
			return;
		}
		if (task.m_failed)
		{
			finish("FAILED", v.m_history.back().m_code);
			return;
		}
		if (frame.m_carry.has_value() && ("HELD" != frame.m_carry->m_state || v.m_id != frame.m_carry->m_task || Truth::True != world.find({ "Holding" }).truth()))
		{
			finish("FAILED", "HOLD_LOST");
			return;
		}
		if (!frame.m_carry.has_value() && Truth::True == world.find({ "Holding" }).truth())
		{
			task.m_root = "OUTCOME_UNKNOWN";
			task.m_stop = true;
			m_runtime.stop();
			return;
		}
		if (0 != task.m_wake && now < task.m_wake)
		{
			return;
		}
		task.m_wake = 0;
		auto observe = [&]()
		{
			uint64_t used = m_runtime.samples(v.m_id);
			if (frame.m_carry.has_value() || used > m_runtime.config().m_extra)
			{
				finish("FAILED", "MISSING_EVIDENCE");
				return;
			}
			if (0 != used && now < task.m_boundary)
			{
				task.m_wake = task.m_boundary;
				return;
			}

			task.m_boundary = now + m_runtime.config().m_refresh;
			task.m_observing = true;
			StepRequest req;
			req.m_skill = "LocateObject";
			req.m_version = 1;
			req.m_args["o"] = { "Object", goal.m_object };
			event("EVIDENCE_NEEDED", std::to_string(used + 1));
			issue(std::move(req));
		};
		if (Truth::Unknown == truth && "deliver" == goal.m_kind && !frame.m_carry.has_value())
		{
			observe();
			return;
		}
		if (task.m_cursor < v.m_current.m_steps.size())
		{
			const StepRequest& step = v.m_current.m_steps[task.m_cursor];
			Result<StrategyReport> probe = frame.m_resolver->probe(step, frame);
			if (!probe.ok())
			{
				finish("FAILED", probe.error().m_code);
				return;
			}
			const StrategyReport& report = probe.value();
			if ("NEED_OBSERVATION" == report.m_status)
			{
				observe();
				return;
			}
			if ("SEARCH_LIMIT" == report.m_status)
			{
				finish("FAILED", "SEARCH_LIMIT");
				return;
			}
			if ("SELECTED" != report.m_status && "WAIT_RESOURCE" != report.m_status)
			{
				replan(report.m_reason);
				return;
			}
			issue(step);
			return;
		}
		if (!v.m_current.m_steps.empty())
		{
			// The executor waited for the head step. The rest of this search
			// was deferred, so resume against its remaining node allowance.
			if ("WAIT" == v.m_current.m_status)
			{
				task.m_cursor = 0;
				v.m_current = {};
				event("WAIT_ENDED");
				return;
			}
			replan("GOAL_CHANGED");
			return;
		}
		if (nullptr == task.m_search)
		{
			Budget remaining = m_budget;
			remaining.m_nodes -= v.m_nodes;
			task.m_search = std::make_unique<Planner>(goal, frame, remaining, v.m_id, v.m_deadline);
			event("SEARCH_STARTED");
		}
		if (!task.m_search->advance())
		{
			return;
		}
		v.m_current = task.m_search->result();
		task.m_search.reset();
		v.m_nodes += v.m_current.m_nodes;
		for (const auto& reason : v.m_current.m_reasons)
		{
			event("BRANCH_PRUNED", reason);
		}
		if ("READY" == v.m_current.m_status)
		{
			std::string detail = std::to_string(v.m_current.m_cost);
			for (const auto& method : v.m_current.m_methods)
			{
				detail += " " + method;
			}
			event("PLAN_PUBLISHED", detail);
			return;
		}
		if ("OBSERVE" == v.m_current.m_status)
		{
			observe();
			return;
		}
		if ("WAIT" == v.m_current.m_status)
		{
			event("WAIT_STARTED");
			issue(v.m_current.m_steps.front());
			if (busy())
			{
				v.m_state = "WAITING";
			}
			return;
		}
		finish("FAILED", v.m_current.m_code.empty() ? "NO_PLAN" : v.m_current.m_code);
	}

	void TaskManager::tick(uint64_t until)
	{
		if (until < m_runtime.now())
		{
			throw Error("INVALID_TIME", "Clock reversed");
		}
		do
		{
			uint64_t at = until;
			if (busy())
			{
				const Task& task = *m_active;
				if (m_runtime.busy() || m_runtime.stopping())
				{
					at = std::min(until, m_runtime.wake());
				}
				else if ("BLOCKED" != task.m_view.m_state)
				{
					at = std::min({ until, task.m_view.m_deadline, task.m_cancel ? m_runtime.now() : std::max(m_runtime.now(), task.m_wake) });
				}
			}
			m_runtime.tick(at);
			if (busy())
			{
				advance();
			}
		} while (m_runtime.now() < until);
	}
}

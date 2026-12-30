#include <robotmind/planning/planner.h>

namespace robotmind::planning
{
	using namespace world;
	using namespace strategy;

	_TyBindings bindings(const Goal& goal, const WorldSnapshot& view)
	{
		_TyBindings args{ { "o", { "Object", goal.m_object } } };
		if (!goal.m_zone.empty())
		{
			args["z"] = { "Zone", goal.m_zone };
			args["r"] = { "Body", view.m_scope.m_body };
		}
		return args;
	}

	namespace
	{
		Condition ground(const Condition& source, const _TyBindings& args, bool negative = false)
		{
			if ("not" == source.m_op)
			{
				return ground(source.m_children.front(), args, !negative);
			}
			Condition out = source;
			out.m_parameters.clear();
			for (auto& arg : out.m_args)
			{
				if ("var" == arg.m_kind)
				{
					arg = args.at(arg.m_id);
				}
			}
			if ("all" == out.m_op || "any" == out.m_op)
			{
				if (negative)
				{
					out.m_op = "all" == out.m_op ? "any" : "all";
				}
				for (auto& child : out.m_children)
				{
					child = ground(child, args, negative);
				}
			}
			else
			{
				for (auto& child : out.m_children)
				{
					child = ground(child, args);
				}
				if (negative)
				{
					return Condition{ "not", source.m_path, "", {}, { out } };
				}
			}
			return out;
		}

		// Only conjunctive literals are mandatory. Alternatives are checked per branch.
		bool consistent(const Condition& node, std::map<std::pair<std::string, std::vector<std::pair<std::string, std::string>>>, bool>& seen)
		{
			if ("all" == node.m_op)
			{
				for (const auto& child : node.m_children)
				{
					if (!consistent(child, seen))
					{
						return false;
					}
				}
				return true;
			}
			bool neg = "not" == node.m_op;
			const Condition& atom = neg ? node.m_children.front() : node;
			if (!atom.m_children.empty())
			{
				return true;
			}
			std::vector<std::pair<std::string, std::string>> args;
			for (const auto& arg : atom.m_args)
			{
				args.emplace_back(arg.m_kind, arg.m_id);
			}
			return neg == seen.try_emplace(std::make_pair(atom.m_op, args), neg).first->second;
		}

		struct Pending
		{
			Condition m_goal;
			std::optional<StepRequest> m_apply;
			bool operator==(const Pending&) const = default;
		};
		struct Branch
		{
			std::vector<Pending> m_stack;
			std::map<FactKey, Truth> m_prediction;
			std::vector<StepRequest> m_steps;
			std::vector<std::string> m_methods;
			std::string m_release;
			uint64_t m_cost{};
		};
	}

	struct Planner::Search
	{
		Goal m_goal;
		ResolutionContext m_frame;
		Budget m_budget;
		std::string m_task;
		uint64_t m_deadline;
		Plan m_result;
		std::vector<Branch> m_frontier;
		std::optional<StepRequest> m_wait;
		bool m_observe{}, m_satisfied{};
		std::vector<Branch> m_visited;

		bool supported(const SkillSpec& skill)
		{
			const auto& entries = m_frame.m_frame->entries();
			std::string mismatch;
			for (const auto& id : m_frame.m_catalog->forSkill(skill.m_id, skill.m_version))
			{
				bool possible = true;
				for (const auto& [role, minimum] : m_frame.m_catalog->m_strategies.at(id).m_roles)
				{
					bool compatible = false;
					std::set<DefinitionKey> versions;
					for (const auto& [key, cap] : entries)
					{
						const DefinitionKey& actual = cap.m_definition.getKey();
						if (actual.supports(minimum))
						{
							compatible = true;
							break;
						}
						if (actual.m_name == minimum.m_name)
						{
							versions.insert(actual);
						}
					}
					if (!compatible)
					{
						possible = false;
						if (!versions.empty() && mismatch.empty())
						{
							mismatch = id + "." + role + " " + minimum.m_name + " required=" + std::to_string(minimum.m_major) + "." + std::to_string(minimum.m_minor);
							for (const auto& version : versions)
							{
								mismatch += " available=" + std::to_string(version.m_major) + "." + std::to_string(version.m_minor);
							}
						}
					}
				}
				if (possible)
				{
					return true;
				}
			}
			reject(mismatch.empty() ? "NO_CAPABILITY" : "VERSION_MISMATCH", mismatch);
			return false;
		}

		FactKey key(const Condition& node) const
		{
			FactKey k{ node.m_op };
			for (const auto& arg : node.m_args)
			{
				if ("Surface" == arg.m_kind || "Zone" == arg.m_kind)
				{
					k.m_id = "Zone" == arg.m_kind && "SupportedBy" == node.m_op ? m_frame.m_world.m_config->m_zones.at(arg.m_id).m_surface : arg.m_id;
				}
			}
			return k;
		}

		Truth truth(const Condition& node, const Branch& branch) const
		{
			if ("not" == node.m_op)
			{
				Truth t = truth(node.m_children.front(), branch);
				return Truth::Unknown == t ? t : Truth::True == t ? Truth::False
				                                                  : Truth::True;
			}
			if ("all" == node.m_op || "any" == node.m_op)
			{
				bool all = "all" == node.m_op;
				Truth pass = all ? Truth::True : Truth::False;
				for (const auto& child : node.m_children)
				{
					Truth t = truth(child, branch);
					if (Truth::Unknown == t)
					{
						pass = t;
					}
					else if (all != (Truth::True == t))
					{
						return t;
					}
				}
				return pass;
			}
			Truth value{};
			if (container::try_vfind(branch.m_prediction, key(node), value))
			{
				return value;
			}
			Result<Evaluation> result = evaluate(node, {}, m_frame.m_world);
			if (!result.ok())
			{
				throw result.error();
			}
			return result.value().m_root.m_truth;
		}

		void reject(const std::string& reason, const std::string& detail = {})
		{
			m_result.m_reasons.push_back(detail.empty() ? reason : reason + " " + detail);
			if (m_result.m_code.empty() || "NO_PLAN" == m_result.m_code || "CYCLIC_DEPENDENCY" == m_result.m_code)
			{
				m_result.m_code = reason;
			}
		}

		void apply(Branch& b, const StepRequest& step)
		{
			const CatalogSnapshot& catalog = *m_frame.m_catalog;
			const SkillSpec& skill = catalog.m_skills.at(step.m_skill);
			std::string method;
			if (b.m_steps.empty())
			{
				Result<StrategyReport> result = m_frame.m_resolver->probe(step, m_frame);
				if (!result.ok())
				{
					reject(result.error().m_code);
					return;
				}
				const StrategyReport& report = result.value();
				if (!report.m_selected.has_value())
				{
					if ("SEARCH_LIMIT" == report.m_status)
					{
						throw Error("SEARCH_LIMIT", "resolver");
					}
					if ("WAIT_RESOURCE" == report.m_status && !m_wait.has_value())
					{
						m_wait = step;
					}
					m_observe = m_observe || "NEED_OBSERVATION" == report.m_status;
					std::string detail;
					if ("OUT_OF_RANGE" == report.m_reason)
					{
						for (const auto& row : report.m_combinations)
						{
							if (container::with(row.m_failures, report.m_reason))
							{
								detail += " " + row.m_strategy;
								for (const auto& [key, value] : row.m_limits)
								{
									detail += " " + key + "=" + std::to_string(value);
								}
							}
						}
					}
					reject(report.m_reason.empty() ? report.m_status : report.m_reason, detail.empty() ? detail : detail.substr(1));
					return;
				}
				method = report.m_combinations.at(*report.m_selected).m_strategy;
			}
			else
			{
				for (const auto& id : catalog.forSkill(step.m_skill, step.m_version))
				{
					const StrategySpec& spec = catalog.m_strategies.at(id);
					if (!b.m_release.empty() && id != b.m_release)
					{
						continue;
					}
					bool possible = true;
					for (const auto& [role, minimum] : spec.m_roles)
					{
						const auto& entries = m_frame.m_frame->entries();
						possible = possible && std::any_of(entries.begin(), entries.end(), [&](const auto& item)
						{
							return item.second.m_definition.getKey().supports(minimum);
						});
					}
					for (const auto& condition : spec.m_applicable)
					{
						if (Truth::False == truth(ground(condition, step.m_args), b))
						{
							possible = false;
						}
					}
					if (possible && (method.empty() || spec.m_cost < catalog.m_strategies.at(method).m_cost || (spec.m_cost == catalog.m_strategies.at(method).m_cost && id < method)))
					{
						method = id;
					}
				}
				if (method.empty())
				{
					reject("NO_COMPATIBLE_BINDING");
					return;
				}
			}
			const StrategySpec& spec = catalog.m_strategies.at(method);
			b.m_release = spec.m_release;
			b.m_cost += spec.m_cost;
			b.m_methods.push_back(method);
			b.m_steps.push_back(step);
			if ("LocateObject" != skill.m_id)
			{
				for (const auto& [id, zone] : m_frame.m_world.m_config->m_zones)
				{
					b.m_prediction[{ "At", id }] = Truth::Unknown;
					b.m_prediction[{ "Stable", id }] = Truth::Unknown;
				}
				for (const auto& surface : m_frame.m_world.m_config->m_surfaces)
				{
					b.m_prediction[{ "SupportedBy", surface }] = Truth::Unknown;
				}
				b.m_prediction[{ "Located" }] = Truth::Unknown;
			}
			for (const auto& effect : skill.m_effects)
			{
				Condition literal = ground(effect, step.m_args);
				bool neg = "not" == literal.m_op;
				b.m_prediction[key(neg ? literal.m_children.front() : literal)] = neg ? Truth::False : Truth::True;
			}
			m_frontier.push_back(std::move(b));
		}

		void expand(Branch& b, const Condition& goal)
		{
			if ("all" == goal.m_op || "any" == goal.m_op)
			{
				bool all = "all" == goal.m_op;
				for (const auto& child : goal.m_children)
				{
					if (Truth::True == truth(child, b))
					{
						continue;
					}
					if (m_frontier.size() >= m_budget.m_nodes)
					{
						throw Error("SEARCH_LIMIT", "nodes");
					}
					Branch next = b;
					next.m_stack.push_back({ child, {} });
					m_frontier.push_back(std::move(next));
					if (all)
					{
						break;
					}
				}
				return;
			}
			bool negative = "not" == goal.m_op;
			const Condition& atom = negative ? goal.m_children.front() : goal;
			EffectKey effect{ atom.m_op, negative, {} };
			for (const auto& arg : atom.m_args)
			{
				effect.m_signature.push_back(arg.m_kind);
			}
			const auto& matches = m_frame.m_catalog->byEffect(effect);
			if (matches.empty())
			{
				if (Truth::Unknown == truth(goal, b))
				{
					m_observe = true;
				}
				reject("NO_PLAN");
				return;
			}
			for (const auto& match : matches)
			{
				const SkillSpec& skill = m_frame.m_catalog->m_skills.at(match.m_id);
				if (!supported(skill))
				{
					continue;
				}
				if ("LocateObject" != skill.m_id && !m_goal.m_motion)
				{
					reject("PERMISSION_DENIED");
					continue;
				}
				_TyBindings args;
				bool valid = true;
				for (size_t i = 0; i < atom.m_args.size(); ++i)
				{
					const std::string& name = match.m_variables.at(i);
					if (args.try_emplace(name, atom.m_args[i]).first->second != atom.m_args[i])
					{
						valid = false;
					}
				}
				if (!valid)
				{
					continue;
				}
				args.try_emplace("r", EntityRef{ "Body", m_frame.m_world.m_scope.m_body });
				args.try_emplace("o", EntityRef{ "Object", m_goal.m_object });
				if (container::with(skill.m_parameters, "z"))
				{
					args.try_emplace("z", EntityRef{ "Zone", m_goal.m_zone });
				}
				if (container::with(args, "z") && args.at("z").m_id != m_goal.m_zone)
				{
					reject("PERMISSION_DENIED");
					continue;
				}
				bool source = container::with(skill.m_parameters, "s");
				_TyNames surfaces = source ? m_goal.m_surfaces : _TyNames{ "" };
				for (const auto& surface : surfaces)
				{
					if (source)
					{
						if (container::with(args, "s") && args.at("s").m_id != surface)
						{
							continue;
						}
						Truth supported = truth(Condition{ "SupportedBy", "", "", { { "Object", m_goal.m_object }, { "Surface", surface } } }, b);
						if (Truth::True != supported)
						{
							m_observe = m_observe || Truth::Unknown == supported;
							continue;
						}
					}
					StepRequest step{ m_task + ".probe", m_task, "probe", skill.m_id, skill.m_version, m_deadline, args, {} };
					if (source)
					{
						step.m_args["s"] = { "Surface", surface };
						step.m_destination = EntityRef{ "Zone", m_goal.m_zone };
					}
					size_t depth = 1;
					bool cycle = false;
					for (const auto& pending : b.m_stack)
					{
						if (pending.m_apply.has_value())
						{
							++depth;
							cycle = cycle || step == *pending.m_apply;
						}
					}
					if (cycle)
					{
						reject("CYCLIC_DEPENDENCY");
						continue;
					}
					if (depth > m_budget.m_depth)
					{
						throw Error("SEARCH_LIMIT", "depth");
					}
					m_result.m_depth = std::max<uint64_t>(m_result.m_depth, depth);
					Condition pre{ "all" };
					for (const auto& item : skill.m_pre)
					{
						pre.m_children.push_back(ground(item, step.m_args));
					}
					for (const auto& item : skill.m_hold)
					{
						Truth t = truth(ground(item, step.m_args), b);
						if (Truth::False == t)
						{
							valid = false;
							reject("HOLD_FAILED");
						}
						if (Truth::Unknown == t && b.m_steps.empty())
						{
							valid = false;
							m_observe = true;
						}
					}
					if (!valid)
					{
						continue;
					}
					Branch next = b;
					next.m_stack.push_back({ std::move(pre), std::move(step) });
					m_frontier.push_back(std::move(next));
				}
			}
		}

		void visit()
		{
			if (m_result.m_nodes >= m_budget.m_nodes)
			{
				throw Error("SEARCH_LIMIT", "nodes");
			}
			++m_result.m_nodes;
			Branch b = std::move(m_frontier.back());
			m_frontier.pop_back();
			// Scope and budget belong to this search. Keep alternatives with
			// different observation requirements or release obligations.
			for (const auto& prior : m_visited)
			{
				if (prior.m_release == b.m_release && prior.m_prediction == b.m_prediction && prior.m_stack == b.m_stack && prior.m_steps == b.m_steps && std::tie(prior.m_cost, prior.m_methods) <= std::tie(b.m_cost, b.m_methods))
				{
					m_result.m_reasons.push_back("DOMINATED");
					return;
				}
			}
			m_visited.push_back(b);
			while (!b.m_stack.empty())
			{
				Pending& top = b.m_stack.back();
				if (Truth::True != truth(top.m_goal, b))
				{
					if (!top.m_goal.m_children.empty() && "not" != top.m_goal.m_op && "any" != top.m_goal.m_op && "all" != top.m_goal.m_op)
					{
						expand(b, top.m_goal);
						return;
					}
					Condition goal = top.m_goal;
					if (!top.m_apply.has_value() && b.m_stack.size() > 1)
					{
						b.m_stack.pop_back();
					}
					expand(b, goal);
					return;
				}
				std::optional<StepRequest> step = std::move(top.m_apply);
				b.m_stack.pop_back();
				if (step.has_value())
				{
					apply(b, *step);
					return;
				}
			}
			if (!b.m_release.empty())
			{
				reject("NO_PLAN");
				return;
			}
			if (b.m_steps.empty())
			{
				m_satisfied = true;
			}
			if (m_result.m_methods.empty() || std::tie(b.m_cost, b.m_methods) < std::tie(m_result.m_cost, m_result.m_methods))
			{
				m_result.m_steps = std::move(b.m_steps);
				m_result.m_methods = std::move(b.m_methods);
				m_result.m_cost = b.m_cost;
			}
		}
	};

	Planner::Planner(const Goal& goal, const ResolutionContext& frame, const Budget& budget, const std::string& task, uint64_t deadline) : m_search(std::make_unique<Search>(Search{ goal, frame, budget, task, deadline }))
	{
		if (nullptr == frame.m_frame || nullptr == frame.m_resolver)
		{
			throw Error("INVALID_CONFIG", "Missing resolution port");
		}
		Branch root;
		root.m_stack.push_back({ ground(goal.m_condition, bindings(goal, frame.m_world)), {} });
		std::map<std::pair<std::string, std::vector<std::pair<std::string, std::string>>>, bool> seen;
		if (!consistent(root.m_stack.front().m_goal, seen))
		{
			m_search->reject("NO_PLAN");
			return;
		}
		m_search->m_frontier.push_back(std::move(root));
	}

	Planner::~Planner() = default;

	const Plan& Planner::result() const
	{
		return m_search->m_result;
	}

	bool Planner::advance()
	{
		Search& s = *m_search;
		Plan& out = s.m_result;
		if (!out.m_status.empty())
		{
			return true;
		}
		try
		{
			for (uint64_t i = 0; i < s.m_budget.m_slice && !s.m_frontier.empty(); ++i)
			{
				s.visit();
			}
			if (!s.m_frontier.empty())
			{
				return false;
			}
			if (!out.m_methods.empty())
			{
				out.m_status = "READY";
				out.m_code.clear();
			}
			else if (s.m_observe)
			{
				out.m_status = "OBSERVE";
				out.m_code = "MISSING_EVIDENCE";
			}
			else if (s.m_wait.has_value())
			{
				out.m_steps.push_back(*s.m_wait);
				out.m_status = "WAIT";
				out.m_code = "RESOURCE_BUSY";
			}
			else if (s.m_satisfied)
			{
				out.m_status = "SATISFIED";
			}
			else
			{
				out.m_status = "FAILED";
				if (out.m_code.empty())
				{
					out.m_code = "NO_PLAN";
				}
			}
		}
		catch (const Error& err)
		{
			out.m_status = "FAILED";
			out.m_code = err.m_code;
			out.m_steps.clear();
			out.m_reasons.push_back(err.m_message);
		}
		return true;
	}
}

#include <robotmind/ports/world.h>

namespace robotmind::world
{
	namespace
	{
		bool matches(const WorldSnapshot& view, const EntityRef& ref)
		{
			const WorldConfig& cfg = *view.m_config;
			if ("Object" == ref.m_kind)
			{
				return cfg.m_object == ref.m_id;
			}
			if ("Body" == ref.m_kind)
			{
				return view.m_scope.m_body == ref.m_id;
			}
			if ("Zone" == ref.m_kind)
			{
				return container::with(cfg.m_zones, ref.m_id);
			}
			if ("Surface" == ref.m_kind)
			{
				return container::with(cfg.m_surfaces, ref.m_id);
			}
			return "Tool" == ref.m_kind && container::with(cfg.m_tools, ref.m_id);
		}

		bool compare(const std::string& op, double a, double b)
		{
			if ("lt" == op)
			{
				return a < b;
			}
			if ("le" == op)
			{
				return a <= b;
			}
			if ("gt" == op)
			{
				return a > b;
			}
			if ("ge" == op)
			{
				return a >= b;
			}
			return "eq" == op ? a == b : a != b;
		}

		Truth combine(const std::string& op, Explanation& out)
		{
			const auto& items = out.m_children;
			if ("all" == op || "any" == op)
			{
				Truth decisive = "all" == op ? Truth::False : Truth::True;
				Truth value = "all" == op ? Truth::True : Truth::False;
				for (const auto& item : items)
				{
					if (decisive == item.m_truth)
					{
						return decisive;
					}
					if (Truth::Unknown == item.m_truth)
					{
						value = Truth::Unknown;
					}
				}
				return value;
			}
			Truth left = items.front().m_truth;
			if ("not" == op)
			{
				return Truth::Unknown == left ? left : Truth::True == left ? Truth::False
				                                                           : Truth::True;
			}
			if (2 != items.size() || Truth::Unknown == left || Truth::Unknown == items.back().m_truth)
			{
				return Truth::Unknown;
			}
			std::optional<bool> result;
			for (double a : items.front().m_values)
			{
				for (double b : items.back().m_values)
				{
					bool pass = compare(op, a, b);
					if (result.has_value() && *result != pass)
					{
						out.m_reason = "CONFLICT";
						return Truth::Unknown;
					}
					result = pass;
				}
			}
			return !result.has_value() ? Truth::Unknown : *result ? Truth::True
			                                                      : Truth::False;
		}

		struct Evaluator
		{
			const _TyBindings& m_args;
			const WorldSnapshot& m_view;
			std::optional<uint64_t> m_after;
			const std::string& m_tool;
			Evaluation m_result;

			Explanation visit(const Condition& node)
			{
				Explanation out{ node.m_path, node.m_op };
				if (!node.m_children.empty())
				{
					for (const auto& child : node.m_children)
					{
						out.m_children.push_back(visit(child));
					}
					out.m_truth = combine(node.m_op, out);
					return out;
				}
				if ("value" == node.m_op)
				{
					out.m_values.push_back(node.m_number);
					out.m_truth = Truth::True;
					return out;
				}
				FactKey key{ node.m_op };
				for (const auto& arg : node.m_args)
				{
					EntityRef ref = arg;
					if ("var" == arg.m_kind && !container::try_vfind(m_args, arg.m_id, ref))
					{
						throw Error("UNBOUND_VARIABLE", "Missing argument", node.m_path, arg.m_id);
					}
					if (!matches(m_view, ref))
					{
						throw Error("TARGET_NOT_FOUND", "Unknown entity", node.m_path, ref.m_id);
					}
					out.m_args.push_back(ref);
					if ("Zone" == ref.m_kind || "Surface" == ref.m_kind)
					{
						key.m_id = "SupportedBy" == node.m_op && "Zone" == ref.m_kind ? m_view.m_config->m_zones.at(ref.m_id).m_surface : ref.m_id;
					}
				}
				const Fact& fact = m_view.find(key);
				Dependencies& deps = m_result.m_dependencies;
				deps.m_versions[key] = fact.m_revision;
				if (fact.m_until.has_value() && (!deps.m_until.has_value() || *fact.m_until < *deps.m_until))
				{
					deps.m_until = fact.m_until;
				}
				out.m_truth = fact.truth();
				out.m_evidence = fact.m_evidence;
				out.m_reason = fact.m_reason;
				bool wrongTool = false;
				bool stale = false;
				for (const auto& ev : out.m_evidence)
				{
					if (!ev.m_reason.empty())
					{
						continue;
					}
					if (m_after.has_value() && ev.m_sample <= *m_after)
					{
						stale = true;
					}
					if ("Holding" == node.m_op && !m_tool.empty() && "engaged" == ev.m_key.m_symbol && m_tool != ev.m_key.m_id && std::get<bool>(ev.m_value))
					{
						wrongTool = true;
					}
					if (std::holds_alternative<double>(ev.m_value))
					{
						out.m_values.push_back(std::get<double>(ev.m_value));
					}
				}
				if (std::holds_alternative<double>(fact.m_value))
				{
					out.m_truth = Truth::True;
				}
				if (stale || wrongTool)
				{
					out.m_truth = Truth::Unknown;
					out.m_reason = stale ? "BEFORE_FENCE" : "TOOL_MISMATCH";
				}
				if (Truth::Unknown == out.m_truth)
				{
					m_result.m_missing.insert(key.m_symbol + "(" + key.m_id + ")");
				}
				return out;
			}
		};
	}

	Result<EntityRef> selectEntity(const std::vector<EntityRef>& matches)
	{
		if (matches.empty())
		{
			return Error("TARGET_NOT_FOUND", "No match");
		}
		if (1 != matches.size())
		{
			return Error("AMBIGUOUS_TARGET", "Select a unique entity");
		}
		return matches.front();
	}

	Result<Evaluation> evaluate(const Condition& condition, const _TyBindings& args, const WorldSnapshot& view, std::optional<uint64_t> after, const std::string& tool)
	{
		if (args.size() != condition.m_parameters.size())
		{
			return Error("UNBOUND_VARIABLE", "Wrong binding count", "$.parameters");
		}
		for (const auto& [name, kind] : condition.m_parameters)
		{
			const auto mIter = args.find(name);
			if (args.end() == mIter || kind != mIter->second.m_kind || !matches(view, mIter->second))
			{
				return Error("TARGET_NOT_FOUND", "Invalid binding", "$.parameters." + name);
			}
		}
		try
		{
			Evaluator evaluator{ args, view, after, tool };
			evaluator.m_result.m_now = view.m_now;
			evaluator.m_result.m_dependencies.m_scope = view.m_scope;
			evaluator.m_result.m_root = evaluator.visit(condition);
			return std::move(evaluator.m_result);
		}
		catch (const Error& err)
		{
			return err;
		}
	}
}

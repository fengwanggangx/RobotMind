#include "worldJson.h"
#include <rapidjson/stringbuffer.h>
#include <rapidjson/writer.h>
#include <robotmind/planning/planner.h>

namespace robotmind::planning
{
	using namespace world::input;

	Result<Budget> parseBudget(const std::string& json)
	{
		try
		{
			rapidjson::Document doc = parse(json);
			fields(doc, "$", { "schema_version", "revision", "max_depth", "max_nodes", "max_replans", "nodes_per_slice", "max_session_tasks" });
			Budget b{ integer(doc, "max_depth", "$"), integer(doc, "max_nodes", "$"), integer(doc, "max_replans", "$"), integer(doc, "nodes_per_slice", "$"), integer(doc, "max_session_tasks", "$") };
			require(1 == integer(doc, "schema_version", "$") && 0 != integer(doc, "revision", "$") && 0 < b.m_depth && b.m_depth <= 8 && b.m_nodes <= 128 && b.m_replans <= 2 && 0 < b.m_slice && b.m_slice <= b.m_nodes && 0 < b.m_capacity, "budget");
			return b;
		}
		catch (const Error& err)
		{
			return err;
		}
	}

	Result<Goal> parseGoal(const std::string& json)
	{
		try
		{
			rapidjson::Document doc = parse(json);
			fields(doc, "$", { "schema_version", "source", "goal", "limits", "timeout_ms" });
			Goal out;
			out.m_source = text(doc, "source", "$");
			out.m_timeout = integer(doc, "timeout_ms", "$");
			require(1 == integer(doc, "schema_version", "$") && 0 < out.m_timeout && out.m_timeout <= 30000, "timeout_ms");
			const Value& goal = field(doc, "goal", "$");
			fields(goal, "goal", { "kind", "parameters", "constraint" });
			out.m_kind = text(goal, "kind", "goal");
			const Value& params = field(goal, "parameters", "goal");
			out.m_object = text(params, "object", "goal.parameters");
			const Value& limits = field(doc, "limits", "$");
			out.m_motion = flag(limits, "allow_motion", "limits");
			std::string vars, base;
			if ("deliver" == out.m_kind)
			{
				fields(params, "goal.parameters", { "object", "zone" });
				out.m_zone = text(params, "zone", "goal.parameters");
				fields(limits, "limits", { "allow_motion", "source_surfaces", "destination_zones" });
				auto names = [&](const char* key, world::_TyNames& ids)
				{
					for (const auto& v : array(limits, key, "limits").GetArray())
					{
						require(v.IsString() && 0 != v.GetStringLength() && ids.insert(robotmind::json::text(v)).second, key);
					}
					require(!ids.empty(), key);
				};
				names("source_surfaces", out.m_surfaces);
				names("destination_zones", out.m_zones);
				vars = R"({"o":"Object","r":"Body","z":"Zone"})";
				base = R"({"all":[{"pred":"At","args":[{"var":"o"},{"var":"z"}]},{"pred":"SupportedBy","args":[{"var":"o"},{"var":"z"}]},{"pred":"Stable","args":[{"var":"o"},{"var":"z"}]},{"not":{"pred":"Holding","args":[{"var":"r"},{"var":"o"}]}},{"pred":"CarryFree","args":[{"var":"r"}]}]})";
			}
			else
			{
				require("locate" == out.m_kind && !out.m_motion, "goal.kind");
				fields(params, "goal.parameters", { "object" });
				fields(limits, "limits", { "allow_motion" });
				vars = R"({"o":"Object"})";
				base = R"({"pred":"Located","args":[{"var":"o"}]})";
			}
			if (goal.HasMember("constraint"))
			{
				rapidjson::StringBuffer buffer;
				rapidjson::Writer<rapidjson::StringBuffer> writer(buffer);
				goal["constraint"].Accept(writer);
				base = R"({"all":[)" + base + "," + buffer.GetString() + "]}";
			}
			Result<world::Condition> compiled = world::compile(R"({"parameters":)" + vars + R"(,"condition":)" + base + "}");
			if (!compiled.ok())
			{
				return compiled.error();
			}
			out.m_condition = std::move(compiled).value();
			return out;
		}
		catch (const Error& err)
		{
			return err;
		}
	}
}

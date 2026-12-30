#include "fixture.h"
#include <rapidjson/stringbuffer.h>
#include <rapidjson/writer.h>

using namespace robotmind;
using namespace robotmind::fixture;

namespace
{
	void emit(const StrategyReport& report)
	{
		rapidjson::StringBuffer buffer;
		rapidjson::Writer<rapidjson::StringBuffer> writer(buffer);
		auto fieldText = [&](const char* key, const std::string& value)
		{
			writer.Key(key);
			writer.String(value.c_str());
		};
		auto list = [&](const char* key, const auto& items)
		{
			writer.Key(key);
			writer.StartArray();
			for (const auto& item : items)
			{
				writer.String(item.c_str());
			}
			writer.EndArray();
		};
		auto roles = [&](const char* key, const _TyRoles& items)
		{
			writer.Key(key);
			writer.StartObject();
			for (const auto& [role, handle] : items)
			{
				const InstanceKey& k = handle.m_key;
				fieldText(role.c_str(), k.m_provider_id + "/" + std::to_string(k.m_generation) + "/" + k.m_export_id);
			}
			writer.EndObject();
		};
		writer.StartObject();
		fieldText("request_id", report.m_id);
		fieldText("body", report.m_scope.m_body_id.m_value);
		fieldText("status", report.m_status);
		fieldText("reason", report.m_reason);
		writer.Key("session_id");
		writer.Uint64(report.m_scope.m_session);
		writer.Key("epoch");
		writer.Uint64(report.m_scope.m_epoch);
		writer.Key("now_ms");
		writer.Uint64(report.m_now);
		writer.Key("registry_revision");
		writer.Uint64(report.m_registry_revision);
		writer.Key("skills_revision");
		writer.Uint64(report.m_skills_revision);
		writer.Key("strategies_revision");
		writer.Uint64(report.m_strategies_revision);
		writer.Key("profile_revision");
		writer.Uint64(report.m_profile_revision);
		writer.Key("resource_revision");
		writer.Uint64(report.m_resource_revision);
		writer.Key("world_revision");
		writer.Uint64(report.m_world_revision);
		writer.Key("nodes");
		writer.Uint64(report.m_nodes);
		writer.Key("incomplete");
		writer.Bool(report.m_incomplete);
		if (report.m_selected.has_value())
		{
			size_t index = *report.m_selected;
			writer.Key("selected_index");
			writer.Uint64(index);
			fieldText("selected", report.m_combinations[index].m_strategy);
		}
		writer.Key("combinations");
		writer.StartArray();
		for (const auto& row : report.m_combinations)
		{
			writer.StartObject();
			fieldText("strategy", row.m_strategy);
			fieldText("release", row.m_release);
			fieldText("status", row.m_status);
			fieldText("tool", row.m_tool);
			fieldText("tcp", row.m_tcp);
			fieldText("deciding_field", row.m_deciding);
			writer.Key("cost");
			writer.Uint(row.m_cost);
			writer.Key("rank");
			writer.Uint64(row.m_rank);
			writer.Key("valid_before");
			writer.Uint64(row.m_until);
			roles("roles", row.m_roles);
			roles("witness", row.m_witness);
			writer.Key("skill_version");
			writer.Uint64(row.m_skill_version);
			writer.Key("strategy_version");
			writer.Uint64(row.m_strategy_version);
			writer.Key("calibration");
			writer.Uint64(row.m_calibration);
			writer.Key("dependencies");
			writer.StartObject();
			for (const auto& [key, version] : row.m_dependencies.m_versions)
			{
				writer.Key((key.m_symbol + ":" + key.m_id).c_str());
				writer.Uint64(version);
			}
			writer.EndObject();
			writer.Key("contracts");
			writer.StartObject();
			for (const auto& [role, key] : row.m_versions)
			{
				fieldText(role.c_str(), key.m_name + "@" + std::to_string(key.m_major) + "." + std::to_string(key.m_minor));
			}
			writer.EndObject();
			list("failures", row.m_failures);
			list("unknown", row.m_unknown);
			list("busy", row.m_busy);
			list("reuse", row.m_reuse);
			list("retain", row.m_retain);
			writer.Key("acquire");
			writer.StartObject();
			for (const auto& [id, access] : row.m_acquire)
			{
				fieldText(id.c_str(), Access::Read == access ? "read" : "exclusive");
			}
			writer.EndObject();
			writer.Key("limits");
			writer.StartObject();
			for (const auto& [key, value] : row.m_limits)
			{
				writer.Key(key.c_str());
				writer.Double(value);
			}
			writer.EndObject();
			writer.Key("checks");
			writer.StartObject();
			for (const auto& [key, value] : row.m_checks)
			{
				fieldText(key.c_str(), CheckResult::Pass == value ? "PASS" : CheckResult::Fail == value  ? "FAIL"
				                                                         : CheckResult::Unknown == value ? "UNKNOWN"
				                                                                                         : "NOT_EVALUATED");
			}
			writer.EndObject();
			writer.Key("conditions");
			writer.StartArray();
			for (const auto& ev : row.m_evaluations)
			{
				writer.StartObject();
				fieldText("op", ev.m_root.m_op);
				fieldText("truth", Truth::True == ev.m_root.m_truth ? "TRUE" : Truth::False == ev.m_root.m_truth ? "FALSE"
				                                                                                                 : "UNKNOWN");
				fieldText("reason", ev.m_root.m_reason);
				list("missing", ev.m_missing);
				writer.EndObject();
			}
			writer.EndArray();
			writer.EndObject();
		}
		writer.EndArray();
		writer.EndObject();
		std::cout << buffer.GetString() << "\n";
	}

	Decision run(Fixture& fixture, const StepRequest& req, const CombinationReport* pick = nullptr)
	{
		ResolutionContext ctx = fixture.context(pick);
		Decision out = checked(ctx.m_resolver->bind(req, ctx));
		emit(out.m_report);
		require(!out.m_report.m_incomplete && ctx.m_world.m_revision == checked(fixture.m_model.snapshot(200)).m_revision && ctx.m_frame->revision() == fixture.m_runtime.snapshot()->revision(), "read-only resolution");
		if (out.m_bound.has_value())
		{
			require("VALID" == checked(ctx.m_resolver->revalidate(*out.m_bound, ctx)).m_status, "recheck");
		}
		return out;
	}

	void scenario(const Value& data, const std::string& body, const std::string& object, const char* step)
	{
		require(1 == body.size() && body[0] >= 'A' && body[0] <= 'D', "body");
		const Value& item = field(field(data, "objects", "$"), object.c_str(), "objects");
		Scenario cfg{ std::string(1, static_cast<char>('a' + body[0] - 'A')), object, number(item, "kg", object), number(item, "width_m", object), flag(item, "jaw", object), flag(item, "cup", object) };
		Fixture fixture(cfg);
		if (nullptr != step)
		{
			run(fixture, checked(parseStep(readFile(step))));
			return;
		}
		Decision decision = run(fixture, fixture.request());
		const std::string expected = text(field(field(data, "expected", "$"), body.c_str(), "expected"), object.c_str(), "expected");
		if ("jaw" == expected || "cup" == expected)
		{
			require(decision.m_bound.has_value(), body + "." + object + " expected " + expected);
			const CombinationReport& pick = decision.m_bound->m_binding;
			const Value& tool = field(field(data, "tools", "$"), expected.c_str(), "tools");
			require(expected == pick.m_tool && pick.m_strategy == text(tool, "pick", "tool") && pick.m_release == text(tool, "place", "tool") && pick.m_cost == integer(tool, "cost", "tool"), "selection");
			Fixture held(cfg);
			Decision place = run(held, held.request("PlaceObject"), &pick);
			require(place.m_bound.has_value() && pick.m_release == place.m_bound->m_binding.m_strategy && 2 == place.m_bound->m_binding.m_reuse.size(), "held placement");
		}
		else
		{
			require(!decision.m_bound.has_value() && "NO_COMPATIBLE_BINDING" == decision.m_report.m_status && expected == decision.m_report.m_reason, body + "." + object + " expected " + expected);
		}
	}
}

int main(int argc, char** argv)
{
	try
	{
		rapidjson::Document data = parse(readFile("plan/RobotMind-scenarios.json"));
		if (4 == argc)
		{
			scenario(data, argv[1], argv[2], argv[3]);
		}
		else
		{
			require(1 == argc, "StrategyInspector [A|B|C|D object step.json]");
			for (const auto& body : data["bodies"].GetObject())
			{
				for (const auto& object : data["objects"].GetObject())
				{
					scenario(data, json::text(body.name), json::text(object.name), nullptr);
				}
			}
		}
		return 0;
	}
	catch (const Error& err)
	{
		std::cerr << err.m_code << " " << err.m_path << " " << err.m_message << "\n";
		return 1;
	}
}

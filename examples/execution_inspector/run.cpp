#include "station.h"

namespace robotmind::demo
{
	_TyNames keys(const Fixture& fixture)
	{
		_TyNames result;
		for (const auto& [key, entry] : fixture.m_runtime.snapshot()->entries())
		{
			for (const auto& [id, mode] : entry.m_instance.getResourceClaims())
			{
				result.insert(id);
			}
		}
		return result;
	}

	Scenario scenario(const std::string& body, const std::string& object)
	{
		rapidjson::Document data = parse(readFile("plan/RobotMind-scenarios.json"));
		const Value& item = field(data["objects"], object.c_str(), "objects");
		require(7 == body.size() && 0 == body.find("robot_") && body.back() >= 'a' && body.back() <= 'd', "body");
		return { body.substr(6), object, number(item, "kg", object), number(item, "width_m", object), flag(item, "jaw", object), flag(item, "cup", object) };
	}

	Run::Run(const Scenario& scene, const Config& cfg, _TyEndpointFactory&& factory) : m_cfg(cfg), m_fixture(scene), m_station(m_fixture, cfg, 0, std::move(factory)), m_resources(m_fixture.m_profile.m_scope, keys(m_fixture)), m_runtime(m_station, m_resources, cfg, m_fixture.m_profile, m_fixture.m_catalog)
	{
	}

	Request Run::request(const std::string& skill, const std::string& step) const
	{
		StepRequest req = m_fixture.request(skill);
		req.m_step = step;
		req.m_deadline = m_cfg.m_task;
		req.m_task = m_station.m_authority.m_task;
		return { req, req.m_id + "." + step, m_station.m_authority.m_ref };
	}

	const StepResult& Run::run(const Request& req)
	{
		checked(m_runtime.submit(req));
		while (m_runtime.busy())
		{
			m_runtime.tick(m_runtime.now() + 10);
		}
		return *m_runtime.get(req.m_step.m_task, req.m_step.m_step);
	}

	const StepResult& Run::pick()
	{
		return run(request("PickUp", "s1"));
	}

	const StepResult& Run::place()
	{
		return run(request("PlaceObject", "s2"));
	}

	size_t Run::count(const std::string& op) const
	{
		return std::count_if(m_station.m_calls.begin(), m_station.m_calls.end(), [&](const Command& cmd)
		{
			return op == cmd.m_operation.m_name;
		});
	}

	size_t Run::events(const std::string& name) const
	{
		const auto& log = m_runtime.log();
		return std::count_if(log.begin(), log.end(), [&](const Record& row)
		{
			return name == row.m_type;
		});
	}

	void Run::check() const
	{
		for (const auto& fault : m_station.m_script)
		{
			require(fault.m_hit, "missed " + fault.m_kind + " at " + fault.m_stage);
		}
		std::set<uint64_t> allowed, started;
		bool pending = false, proven = false, done = false;
		for (const auto& row : m_runtime.log())
		{
			if ("RECEIVED" == row.m_type)
			{
				proven = false;
				done = false;
			}
			if ("GATE" == row.m_type && "ALLOW" == row.m_payload.at("decision"))
			{
				require(allowed.insert(row.m_command).second && !row.m_payload.at("lease").empty(), "gate");
			}
			if ("PENDING" == row.m_type)
			{
				pending = true;
			}
			if ("CLEARED" == row.m_type)
			{
				pending = false;
			}
			if ("VERIFY" == row.m_type)
			{
				proven = "VERIFIED" == row.m_payload.at("status");
			}
			if ("SUCCEEDED" == row.m_type)
			{
				require(proven, "unverified success");
			}
			if ("SUCCEEDED" == row.m_type || "BLOCKED" == row.m_type || "FAILED" == row.m_type || "CANCELED" == row.m_type)
			{
				done = true;
			}
			if ("START" == row.m_type)
			{
				require(!done && container::with(allowed, row.m_command) && started.insert(row.m_command).second, "unauthorized start");
				const std::string& op = row.m_payload.at("operation");
				if ("jaw.close" == op || "vacuum.on" == op)
				{
					require(pending, "missing carry");
				}
			}
		}
		require(started.size() == m_station.m_calls.size(), "start count");
		for (const auto& cmd : m_station.m_calls)
		{
			require(1 == started.erase(cmd.m_identity.m_id) && cmd.m_at < cmd.m_deadline && !cmd.m_leases.empty(), "endpoint");
		}
		if (!m_runtime.busy() && !m_runtime.carry().has_value() && m_resources.isolated().empty())
		{
			ResourceView view = m_resources.view();
			for (const auto& [key, owners] : view.m_records)
			{
				require(owners.empty(), "leak " + key);
			}
		}
	}

	std::string jsonLog(const Fixture& fixture, const Runtime& runtime, const std::string& scenario)
	{
		std::string out;
		for (const auto& row : runtime.log())
		{
			rapidjson::StringBuffer buffer;
			rapidjson::Writer<rapidjson::StringBuffer> writer(buffer);
			auto put = [&](const char* name, const std::string& value)
			{
				writer.Key(name);
				writer.String(value.c_str());
			};
			auto num = [&](const char* name, uint64_t value)
			{
				writer.Key(name);
				writer.Uint64(value);
			};
			writer.StartObject();
			put("scenario", scenario);
			num("session_id", fixture.m_scope.m_session);
			num("epoch", fixture.m_scope.m_epoch);
			num("seq", row.m_seq);
			num("time_ms", row.m_now);
			put("event_type", row.m_type);
			put("trace_id", row.m_trace);
			put("task", row.m_task);
			put("step", row.m_step);
			num("attempt", row.m_attempt);
			put("stage", row.m_stage);
			num("command_id", row.m_command);
			writer.Key("payload");
			writer.StartObject();
			for (const auto& [key, value] : row.m_payload)
			{
				put(key.c_str(), value);
			}
			writer.EndObject();
			writer.EndObject();
			out += buffer.GetString();
			out += "\n";
		}
		return out;
	}
}

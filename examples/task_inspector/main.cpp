#include "session.h"

namespace robotmind::demo
{
	void emit(const Session& session, const task::View& view, const std::string& name)
	{
		const Run& r = session.m_run;
		r.check();
		size_t cursor = 0;
		uint64_t seq = 0, plan = 0;
		auto write = [&](uint64_t now, const std::string& type, const std::string& step, uint64_t attempt, uint64_t command, const _TyInfo& payload, uint64_t original)
		{
			rapidjson::StringBuffer buffer;
			rapidjson::Writer<rapidjson::StringBuffer> writer(buffer);
			auto put = [&](const char* key, const std::string& value)
			{
				writer.Key(key);
				writer.String(value.c_str());
			};
			auto num = [&](const char* key, uint64_t value)
			{
				writer.Key(key);
				writer.Uint64(value);
			};
			writer.StartObject();
			put("scenario", name);
			put("task_id", view.m_id);
			put("trace_id", view.m_id);
			num("session_id", r.m_fixture.m_scope.m_session);
			num("epoch", r.m_fixture.m_scope.m_epoch);
			num("seq", ++seq);
			num("time_ms", now);
			num("plan_id", plan);
			put("event_type", type);
			put("step_id", step);
			num("attempt_id", attempt);
			num("command_id", command);
			num("execution_seq", original);
			writer.Key("payload");
			writer.StartObject();
			for (const auto& [key, value] : payload)
			{
				put(key.c_str(), value);
			}
			writer.EndObject();
			writer.EndObject();
			std::cout << buffer.GetString() << "\n";
		};
		const auto& log = r.m_runtime.log();
		for (const auto& ev : view.m_events)
		{
			while (cursor < ev.m_after)
			{
				const Record& row = log.at(cursor++);
				_TyInfo payload = row.m_payload;
				payload["stage"] = row.m_stage;
				write(row.m_now, row.m_type, row.m_step, row.m_attempt, row.m_command, payload, row.m_seq);
			}
			plan = ev.m_plan;
			_TyInfo payload{ { "detail", ev.m_detail } };
			if ("TASK_TERMINAL" == ev.m_type || "BLOCKED" == ev.m_type)
			{
				payload["state"] = view.m_state;
				payload["reason"] = view.m_code;
				payload["nodes"] = std::to_string(view.m_nodes);
				payload["replans"] = std::to_string(view.m_replans);
				payload["impact"] = view.m_impact;
				for (const auto& [key, revision] : view.m_goal.m_dependencies.m_versions)
				{
					payload["fact/" + key.m_symbol + "/" + key.m_id] = std::to_string(revision);
				}
			}
			write(ev.m_time, ev.m_type, ev.m_step, 0, 0, payload, 0);
		}
	}

	void matrix()
	{
		rapidjson::Document data = parse(readFile("plan/RobotMind-scenarios.json"));
		for (const auto& body : data["bodies"].GetObject())
		{
			for (const auto& object : data["objects"].GetObject())
			{
				std::string robot = json::text(body.name), item = json::text(object.name), id = robot + "." + item;
				Session session(scenario("robot_" + std::string(1, static_cast<char>('a' + robot.front() - 'A')), item));
				const task::View& v = session.run(delivery(item));
				emit(session, v, id);
				std::string expected = text(data["expected"][robot.c_str()], item.c_str(), id);
				if ("jaw" == expected || "cup" == expected)
				{
					const Value& tool = data["tools"][expected.c_str()];
					require("SUCCEEDED" == v.m_state && Truth::True == v.m_goal.m_root.m_truth && 2 == v.m_history.size() && text(tool, "pick", id) == v.m_history.front().m_method && text(tool, "place", id) == v.m_history.back().m_method, id + " " + v.m_code);
				}
				else
				{
					require("FAILED" == v.m_state && expected == v.m_code && session.m_run.m_station.m_tokens.empty(), id + " " + v.m_code);
				}
			}
		}
	}

	void replay(const std::string& path)
	{
		rapidjson::Document doc = parse(readFile(path));
		fields(doc, "$", { "schema_version", "scenario_id", "body", "fixture", "request_file", "idempotency_key", "events" });
		require(1 == integer(doc, "schema_version", "$") && "two_sources" == text(doc, "fixture", "$"), "fixture");
		std::string req = readFile(text(doc, "request_file", "$"));
		Scenario scene = scenario(text(doc, "body", "$"), checked(planning::parseGoal(req)).m_object);
		scene.m_two_sources = true;
		Session session(scene);
		std::string id = checked(session.m_tasks.submit(req, text(doc, "idempotency_key", "$")));
		const Value& events = array(doc, "events", "$");
		require(1 == events.Size(), "events");
		const Value& ev = events[0];
		fields(ev, "event", { "on", "occurrence", "kind", "surface" });
		require("PLAN_PUBLISHED" == text(ev, "on", "event") && 1 == integer(ev, "occurrence", "event") && "move_object_and_resample" == text(ev, "kind", "event"), "event");
		session.publish(id);
		session.change(text(ev, "surface", "event"));
		const task::View& view = session.finish(id);
		emit(session, view, text(doc, "scenario_id", "$"));
		require(1 == view.m_replans && "SUCCEEDED" == view.m_state, "replan " + view.m_code);
	}
}

int main(int argc, char** argv)
{
	using namespace robotmind;
	using namespace demo;
	try
	{
		if (1 == argc)
		{
			matrix();
		}
		else if (3 == argc && "--scenario" == std::string_view(argv[1]))
		{
			replay(argv[2]);
		}
		else
		{
			require(5 == argc && 1 == std::string_view(argv[1]).size() && "--key" == std::string_view(argv[3]), "TaskInspector BODY REQUEST --key KEY");
			std::string req = readFile(argv[2]);
			Session session(scenario("robot_" + std::string(1, static_cast<char>('a' + argv[1][0] - 'A')), checked(planning::parseGoal(req)).m_object));
			emit(session, session.run(req, argv[4]), argv[1]);
		}
		return 0;
	}
	catch (const Error& err)
	{
		std::cerr << err.m_code << " " << err.m_path << " " << err.m_message << "\n";
		return 1;
	}
}

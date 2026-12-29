#include "emit.h"

namespace robotmind::demo
{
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

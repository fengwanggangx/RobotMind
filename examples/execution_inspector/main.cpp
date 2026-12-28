#include "station.h"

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
				Run run(scenario("robot_" + std::string(1, static_cast<char>('a' + robot.front() - 'A')), item));
				const StepResult& pick = run.pick();
				std::string expected = text(data["expected"][robot.c_str()], item.c_str(), id);
				if ("jaw" == expected || "cup" == expected)
				{

					require("SUCCEEDED" == pick.m_state && "HELD" == pick.m_carry && 2 == pick.m_retained.size() && text(data["tools"][expected.c_str()], "pick", id) == pick.m_method, id + " pick " + pick.m_code);
					const StepResult& place = run.place();
					require("SUCCEEDED" == place.m_state && "CLEARED" == place.m_carry && text(data["tools"][expected.c_str()], "place", id) == place.m_method, id + " place " + place.m_code);
					bool jaw = "jaw" == expected;
					require(6 == run.count("arm.move") && (jaw ? 2 : 0) == run.count("jaw.open") && (jaw ? 1 : 0) == run.count("jaw.close") && (jaw ? 0 : 1) == run.count("vacuum.on") && (jaw ? 0 : 1) == run.count("vacuum.off"), id + " counts");
				}
				else
				{
					require(expected == pick.m_code && run.m_station.m_tokens.empty(), id + " rejection " + pick.m_code);
				}
				run.check();
				std::cout << jsonLog(run.m_fixture, run.m_runtime, id);
			}
		}
	}

	void script(const std::string& path)
	{
		rapidjson::Document doc = parse(readFile(path));
		fields(doc, "$", { "schema_version", "scenario_id", "body", "object", "task_id", "deadline_ms", "steps", "faults" });
		require(1 == integer(doc, "schema_version", "$"), "version");
		std::string id = text(doc, "scenario_id", "$");
		Run run(scenario(text(doc, "body", "$"), text(doc, "object", "$")));
		run.m_station.m_authority.m_task = text(doc, "task_id", "$");
		for (const auto& item : array(doc, "faults", "$").GetArray())
		{
			fields(item, "fault", { "stage", "kind", "step_id", "when", "role", "occurrence" });
			Fault fault{ text(item, "stage", "fault"), text(item, "kind", "fault"), text(item, "step_id", "fault"), text(item, "when", "fault"), text(item, "role", "fault"), integer(item, "occurrence", "fault") };
			_TyNames kinds{ "disconnect", "empty", "unstable", "residual", "supported", "stuck", "floating", "invalid", "late", "lost", "ready", "mass" };
			require(container::with(kinds, fault.m_kind) && "after_effect" == fault.m_when, "fault kind");
			run.m_station.m_script.push_back(fault);
		}
		for (const auto& step : array(doc, "steps", "$").GetArray())
		{
			fields(step, "step", { "skill", "step_id", "source", "destination", "zone" });
			Request req = run.request(text(step, "skill", "step"), text(step, "step_id", "step"));
			req.m_step.m_deadline = integer(doc, "deadline_ms", "$");
			if ("PickUp" == req.m_step.m_skill)
			{
				req.m_step.m_args.at("s").m_id = text(step, "source", "step");
				req.m_step.m_destination->m_id = text(step, "destination", "step");
			}
			if ("PlaceObject" == req.m_step.m_skill)
			{
				req.m_step.m_args.at("z").m_id = text(step, "zone", "step");
			}
			if ("SUCCEEDED" != run.run(req).m_state)
			{
				break;
			}
		}
		run.check();
		std::cout << jsonLog(run.m_fixture, run.m_runtime, id);
	}
}

int main(int argc, char** argv)
{
	try
	{
		if (1 == argc)
		{
			robotmind::demo::matrix();
		}
		else if (2 == argc)
		{
			robotmind::demo::script(argv[1]);
		}
		else
		{
			return 2;
		}
		return 0;
	}
	catch (const robotmind::Error& err)
	{
		std::cerr << err.m_code << " " << err.m_path << " " << err.m_message << "\n";
	}
	catch (const std::exception& err)
	{
		std::cerr << err.what() << "\n";
	}
	return 1;
}

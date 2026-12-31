#include "emit.h"

int main()
{
	using namespace robotmind;
	using namespace demo;
	try
	{
		Scenario scene = scenario("robot_d", "bottle");
		scene.m_pose = false;
		Session session(scene);
		Run& run = session.m_run;
		ResolutionContext initial = run.m_runtime.capture();
		require(!std::holds_alternative<Pose>(initial.m_world.find({ "pose" }).m_value) && Truth::True != initial.m_world.find({ "Located" }).truth(), "initial pose");
		std::string request = readFile("configs/task-locate.json");
		const task::View& view = session.run(request);
		require("SUCCEEDED" == view.m_state && Truth::True == view.m_goal.m_root.m_truth && 1 == view.m_history.size(), "locate");
		const StepResult& step = view.m_history.front();
		require("VisualLocate" == step.m_method && step.m_proof.has_value() && "VERIFIED" == step.m_proof->m_status, "verification");
		const _TyNames& isolated = run.m_resources.isolated();
		require(!run.m_runtime.busy() && !run.m_runtime.carry().has_value() && isolated.empty() && run.m_station.m_tokens.empty(), "resources");
		emit(session, view, "D.locate");

		rapidjson::StringBuffer buffer;
		rapidjson::Writer<rapidjson::StringBuffer> out(buffer);
		out.StartObject();
		out.Key("request");
		out.RawValue(request.data(), request.size(), rapidjson::kObjectType);
		out.Key("initial_world");
		out.Uint64(initial.m_world.m_revision);
		out.Key("calls");
		out.StartArray();
		for (const auto& cmd : run.m_station.m_calls)
		{
			const Identity& id = cmd.m_identity;
			out.StartObject();
			out.Key("session_id");
			out.Uint64(id.m_endpoint.m_scope.m_session);
			out.Key("command_id");
			out.Uint64(id.m_id);
			out.Key("role");
			out.String(id.m_role.c_str());
			out.Key("operation");
			out.String(cmd.m_operation.m_name.c_str());
			out.Key("provider");
			out.String(id.m_endpoint.m_key.m_provider_id.c_str());
			out.Key("generation");
			out.Uint64(id.m_endpoint.m_key.m_generation);
			out.Key("time_ms");
			out.Uint64(cmd.m_at);
			out.Key("deadline");
			out.Uint64(cmd.m_deadline);
			out.EndObject();
		}
		out.EndArray();
		out.Key("sources");
		out.StartArray();
		for (const auto& ev : view.m_goal.m_root.m_evidence)
		{
			out.StartObject();
			out.Key("channel");
			out.String(ev.m_key.m_symbol.c_str());
			out.Key("source");
			out.String(ev.m_source.c_str());
			out.Key("generation");
			out.Uint64(ev.m_generation);
			out.Key("seq");
			out.Uint64(ev.m_seq);
			out.Key("sample");
			out.Uint64(ev.m_sample);
			out.Key("until");
			out.Uint64(ev.m_until);
			out.EndObject();
		}
		out.EndArray();
		out.Key("owners");
		size_t owners = 0;
		ResourceView resources = run.m_resources.view();
		for (const auto& record : resources.m_records)
		{
			owners += record.second.size();
		}
		out.Uint64(owners);
		out.Key("isolated");
		out.Uint64(isolated.size());
		out.Key("tokens");
		out.Uint64(run.m_station.m_tokens.size());
		out.Key("stops");
		out.Uint64(run.m_station.m_stops);
		out.EndObject();
		std::cerr << buffer.GetString() << "\n";
		return 0;
	}
	catch (const Error& err)
	{
		std::cerr << err.m_code << " " << err.m_path << " " << err.m_message << "\n";
		return 1;
	}
}

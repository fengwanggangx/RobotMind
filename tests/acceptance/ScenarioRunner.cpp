#include "emit.h"

namespace robotmind::demo
{
	void switchTest()
	{
		Run run(scenario("robot_c", "box"));
		Fixture& f = run.m_fixture;
		require("SUCCEEDED" == run.pick().m_state && !run.m_runtime.canSwitch(), "held");
		require("SUCCEEDED" == run.place().m_state && run.m_runtime.canSwitch(), "idle");
		WorldScope old = f.m_scope;
		BodyId other = checked(f.m_manager.loadBody("plan/V0.0.1/robot_a.json"));
		uint64_t now = run.m_runtime.now();
		for (const auto& id : { other, BodyId{ old.m_body } })
		{
			checked(f.m_runtime.activateAndAssemble(simulationInput(), checked(loadProviderPlan("configs/providers.json", id)), now));
			const RegistryScope& scope = f.m_runtime.snapshot()->scope();
			require(old.m_session == scope.m_session && f.m_scope.m_epoch < scope.m_epoch, "epoch");
			f.m_scope = { scope.m_session, scope.m_epoch, f.m_config.m_revision, id.m_value, scope.m_config };
			checked(f.m_model.activate(f.m_scope, f.m_config, now));
			std::cout << id.m_value << " " << scope.m_session << " " << scope.m_epoch << "\n";
		}
		f.m_sensor = checked(f.m_model.connect("sensor", 1));
		require(!f.m_sensor->ingest({ old, 900, now, 500, { { { "identity" }, false } } }, now).ok(), "old batch");
		std::unique_ptr<ObservationPort> body = checked(f.m_model.connect("body", 1));
		checked(body->ingest({ f.m_scope, 1, now, 500, { { { "ready" }, true } } }, now));
		ResolutionFrame frame = checked(f.m_runtime.captureResolutionFrame(now));
		BindingProfile& profile = f.m_profile;
		profile = checked(parseProfile(readFile("configs/binding-profiles.json"), frame));
		ResourceManager resources(profile.m_scope, keys(f));
		Station station(f, run.m_cfg, now);
		Runtime runtime(station, resources, run.m_cfg, profile, f.m_catalog, now);
		size_t calls = run.m_station.m_calls.size();
		const Command& prior = run.m_station.m_calls.front();
		Result<std::string> stale = runtime.replay(prior);
		require(!stale.ok() && "STALE_BINDING" == stale.error().m_code && calls == run.m_station.m_calls.size(), "old command");
		Command current = prior;
		current.m_identity.m_endpoint.m_scope = profile.m_scope;
		Result<std::string> fresh = runtime.replay(current);
		require(!fresh.ok() && "NOT_FOUND" == fresh.error().m_code && station.m_calls.empty(), "current scope");
		task::TaskManager tasks(runtime, { "tester", "operator", { "box" }, { "source" }, { "delivery" }, true }, {});
		std::string id = checked(tasks.submit(delivery(), "new"));
		while (tasks.busy() && runtime.now() < now + 30000 && "BLOCKED" != tasks.get(id)->m_state)
		{
			tasks.tick(runtime.now() + 10);
		}
		require("SUCCEEDED" == tasks.get(id)->m_state && !station.m_calls.empty(), "new task " + tasks.get(id)->m_code);
	}

	void invalidTest()
	{
		Session s(scenario("robot_c", "box"));
		std::string input = delivery();
		for (const auto& key : { "command", "device", "unexpected" })
		{
			for (size_t pos : { size_t{ 1 }, input.find("\"object\"") })
			{
				std::string bad = input;
				bad.insert(pos, "\"" + std::string(key) + "\":1,");
				Result<std::string> result = s.m_tasks.submit(bad, "same");
				require(!result.ok() && !s.m_tasks.busy() && s.m_run.m_station.m_calls.empty(), "accepted invalid");
				std::cout << result.error().m_code << " " << result.error().m_path << " " << key << "\n";
			}
		}
		require("SUCCEEDED" == s.run(input, "same").m_state, "occupied");
	}

	void probe(const std::string& name, const std::string& body, const std::string& object)
	{
		Scenario scene = scenario(body, object);
		scene.m_pose = "locate" != name;
		scene.m_two_sources = "replan" == name;
		scene.m_extra = "alternate" == name || "reverse" == name;
		scene.m_reverse = "reverse" == name;
		scene.m_split = "split" == name;
		Session session(scene);
		Run& run = session.m_run;
		Station& station = run.m_station;
		if (scene.m_extra)
		{
			CapabilityRuntime& registry = run.m_fixture.m_runtime;
			const RegistrySnapshot& active = *registry.snapshot();
			checked(registry.withdrawProvider({ active.scope(), "jaw_provider", active.providers().at("jaw_provider"), active.structureRevision() }, 0));
		}
		if ("before" == name)
		{
			station.m_disconnect_after_bind = &run.m_runtime.log();
		}
		if ("lost" == name)
		{
			station.m_script.push_back({ "lift", "disconnect", "", "after_effect", "close" });
		}
		if ("supplement" == name)
		{
			session.change("delivery_pad");
		}
		std::string request = scene.m_two_sources ? readFile("configs/task-two-sources.json") : delivery(object);
		std::string id = checked(session.m_tasks.submit(request, "m6"));
		if (scene.m_two_sources)
		{
			session.publish(id);
			session.change("alternate");
		}
		const task::View& view = *session.m_tasks.get(id);
		for (size_t tick = 0; session.m_tasks.busy() && "BLOCKED" != view.m_state; ++tick)
		{
			require(tick < 6000, "tick limit");
			session.m_tasks.tick(run.m_runtime.now() + 10);
		}
		require(nullptr == station.m_disconnect_after_bind, "missed pre-dispatch disconnect");
		emit(session, view, name);
		rapidjson::StringBuffer buffer;
		rapidjson::Writer<rapidjson::StringBuffer> out(buffer);
		out.StartObject();
		out.Key("request");
		out.RawValue(request.data(), request.size(), rapidjson::kObjectType);
		out.Key("state");
		out.String(view.m_state.c_str());
		out.Key("reason");
		out.String(view.m_code.c_str());
		out.Key("goal");
		out.Bool(Truth::True == view.m_goal.m_root.m_truth);
		out.Key("clauses");
		out.StartArray();
		for (const auto& child : view.m_goal.m_root.m_children)
		{
			out.Bool(Truth::True == child.m_truth);
		}
		out.EndArray();
		out.Key("methods");
		out.StartArray();
		for (const auto& step : view.m_history)
		{
			out.String(step.m_method.c_str());
		}
		out.EndArray();
		out.Key("isolated");
		out.StartArray();
		for (const auto& key : run.m_resources.isolated())
		{
			out.String(key.c_str());
		}
		out.EndArray();
		size_t count = 0;
		ResourceView resources = run.m_resources.view();
		for (const auto& [key, owners] : resources.m_records)
		{
			count += owners.size();
		}
		out.Key("owners");
		out.Uint64(count);
		out.Key("stops");
		out.Uint64(station.m_stops);
		out.Key("carry");
		out.String(run.m_runtime.carry().has_value() ? run.m_runtime.carry()->m_state.c_str() : "");
		out.Key("faults");
		out.StartArray();
		for (const auto& fault : station.m_script)
		{
			out.StartArray();
			out.String(fault.m_stage.c_str());
			out.String(fault.m_kind.c_str());
			out.Uint64(fault.m_seen);
			out.Bool(fault.m_hit);
			out.EndArray();
		}
		out.EndArray();
		out.Key("calls");
		out.StartArray();
		for (const auto& cmd : station.m_calls)
		{
			const Identity& identity = cmd.m_identity;
			out.StartObject();
			out.Key("command_id");
			out.Uint64(identity.m_id);
			out.Key("operation");
			out.String(cmd.m_operation.m_name.c_str());
			out.Key("provider");
			out.String(identity.m_endpoint.m_key.m_provider_id.c_str());
			out.Key("tool");
			out.String(cmd.m_tool.c_str());
			out.Key("step");
			out.String(identity.m_step.c_str());
			out.Key("stage");
			out.String(identity.m_stage.c_str());
			out.Key("time_ms");
			out.Uint64(cmd.m_at);
			out.Key("deadline");
			out.Uint64(cmd.m_deadline);
			out.Key("leases");
			out.StartArray();
			for (const auto& lease : cmd.m_leases)
			{
				out.StartArray();
				out.String(lease.m_owner.c_str());
				out.Uint64(lease.m_until);
				for (const auto& [key, token] : lease.m_tokens)
				{
					out.String(key.c_str());
					out.Uint64(token);
				}
				out.EndArray();
			}
			out.EndArray();
			out.EndObject();
		}
		out.EndArray();
		out.EndObject();
		std::cerr << buffer.GetString() << "\n";
	}
}

int main(int argc, char** argv)
{
	using namespace robotmind;
	using namespace demo;
	try
	{
		require(4 == argc, "scenario body object");
		std::string name = argv[1];
		if ("switch" == name)
		{
			switchTest();
		}
		else if ("invalid" == name)
		{
			invalidTest();
		}
		else
		{
			probe(name, argv[2], argv[3]);
		}
		return 0;
	}
	catch (const Error& err)
	{
		std::cerr << err.m_code << " " << err.m_path << " " << err.m_message << "\n";
		return 1;
	}
}

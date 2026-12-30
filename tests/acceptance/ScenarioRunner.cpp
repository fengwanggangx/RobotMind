#include "emit.h"
#include <robotmind/common/numeric.h>

namespace robotmind::demo
{
	using _TyWriter = rapidjson::Writer<rapidjson::StringBuffer>;

	void sources(_TyWriter& out, const Explanation& node)
	{
		for (const auto& ev : node.m_evidence)
		{
			out.StartObject();
			out.Key("predicate");
			out.String(node.m_op.c_str());
			out.Key("channel");
			out.String(ev.m_key.m_symbol.c_str());
			out.Key("source");
			out.String(ev.m_source.c_str());
			out.Key("generation");
			out.Uint64(ev.m_generation);
			out.Key("seq");
			out.Uint64(ev.m_seq);
			out.Key("index");
			out.Uint64(ev.m_index);
			out.Key("sample");
			out.Uint64(ev.m_sample);
			out.Key("until");
			out.Uint64(ev.m_until);
			out.Key("reason");
			out.String(ev.m_reason.c_str());
			out.EndObject();
		}
		for (const auto& child : node.m_children)
		{
			sources(out, child);
		}
	}

	void evaluation(_TyWriter& out, const Evaluation& value)
	{
		out.Key("session_id");
		out.Uint64(value.m_dependencies.m_scope.m_session);
		out.Key("epoch");
		out.Uint64(value.m_dependencies.m_scope.m_epoch);
		out.Key("time_ms");
		out.Uint64(value.m_now);
		out.Key("true");
		out.Bool(Truth::True == value.m_root.m_truth);
		out.Key("versions");
		out.StartObject();
		for (const auto& [key, version] : value.m_dependencies.m_versions)
		{
			std::string name = "fact/" + key.m_symbol + "/" + key.m_id;
			out.Key(name.c_str());
			out.Uint64(version);
		}
		out.EndObject();
		out.Key("sources");
		out.StartArray();
		sources(out, value.m_root);
		out.EndArray();
	}

	void proofs(_TyWriter& out, const task::View& view)
	{
		out.Key("proofs");
		out.StartArray();
		for (const auto& result : view.m_history)
		{
			if ("SUCCEEDED" != result.m_state)
			{
				continue;
			}
			require(result.m_proof.has_value() && "VERIFIED" == result.m_proof->m_status, "missing postcondition");
			const auto vIter = std::find_if(view.m_events.begin(), view.m_events.end(), [&](const task::Event& ev)
			{
				return "STEP_SUBMITTED" == ev.m_type && result.m_verified_step == ev.m_step;
			});
			require(view.m_events.end() != vIter, "unowned step");
			out.StartObject();
			out.Key("task_id");
			out.String(view.m_id.c_str());
			out.Key("plan_id");
			out.Uint64(vIter->m_plan);
			out.Key("step_id");
			out.String(result.m_verified_step.c_str());
			out.Key("attempt_id");
			out.Uint64(result.m_attempt);
			out.Key("world");
			out.Uint64(result.m_verified_world);
			out.Key("after");
			out.Uint64(result.m_after);
			out.Key("deadline");
			out.Uint64(result.m_deadline);
			evaluation(out, result.m_proof->m_evaluation);
			out.EndObject();
		}
		out.EndArray();
		if ("SUCCEEDED" == view.m_state)
		{
			out.Key("goal_proof");
			out.StartObject();
			evaluation(out, view.m_goal);
			out.EndObject();
		}
	}

	void restartTest(const std::string& previous)
	{
		uint64_t old = 0;
		require(utility::to_number(previous, old) && 0 != old, "old session");
		Session session(scenario("robot_c", "box"));
		Run& run = session.m_run;
		Fixture& f = run.m_fixture;
		WorldScope scope = f.m_scope;
		require(scope.m_session != old && 1 == scope.m_epoch, "session reused");
		scope.m_session = old;
		uint64_t before = checked(f.m_model.snapshot(0)).m_revision;
		Result<uint64_t> stale = f.m_sensor->ingest({ scope, 900, 0, 500, { { { "identity" }, false } } }, 0);
		require(!stale.ok() && "SCOPE_MISMATCH" == stale.error().m_code && before == checked(f.m_model.snapshot(0)).m_revision, "old observation");
		require("SUCCEEDED" == session.run(delivery()).m_state, "new delivery");
		size_t count = run.m_station.m_calls.size();
		Command cmd = run.m_station.m_calls.front();
		require("SUCCEEDED" == checked(run.m_runtime.replay(cmd)), "current command");
		cmd.m_identity.m_endpoint.m_scope.m_session = old;
		Result<std::string> rejected = run.m_runtime.replay(cmd);
		require(!rejected.ok() && "STALE_BINDING" == rejected.error().m_code && count == run.m_station.m_calls.size(), "old session command");
		std::cout << scope.m_session << " " << f.m_scope.m_session << " " << scope.m_epoch << " " << before << " " << count << " SCOPE_MISMATCH STALE_BINDING SUCCEEDED\n";
	}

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
		uint64_t revision = checked(f.m_model.snapshot(now)).m_revision;
		require(!f.m_sensor->ingest({ old, 900, now, 500, { { { "identity" }, false } } }, now).ok(), "old batch");
		require(revision == checked(f.m_model.snapshot(now)).m_revision, "stale world change");
		std::cout << "unchanged " << revision << " rejected_seq 900\n";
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
				std::cout << result.error().m_code << " " << result.error().m_path << " " << key << " calls=" << s.m_run.m_station.m_calls.size() << "\n";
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
		proofs(out, view);
		out.Key("calls");
		out.StartArray();
		for (const auto& cmd : station.m_calls)
		{
			const Identity& identity = cmd.m_identity;
			out.StartObject();
			out.Key("session_id");
			out.Uint64(identity.m_endpoint.m_scope.m_session);
			out.Key("epoch");
			out.Uint64(identity.m_endpoint.m_scope.m_epoch);
			out.Key("task_id");
			out.String(identity.m_task.c_str());
			out.Key("attempt_id");
			out.Uint64(identity.m_attempt);
			out.Key("generation");
			out.Uint64(identity.m_endpoint.m_key.m_generation);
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
		if ("restart" == name)
		{
			restartTest(argv[2]);
		}
		else if ("switch" == name)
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

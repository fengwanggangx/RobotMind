#include "session.h"

namespace robotmind::demo
{
	using namespace planning;
	using task::View;

	void require(bool passed, const std::string& label)
	{
		world::input::require(passed, label);
		std::cout << "PASS " << label << "\n";
	}

	std::string replace(std::string s, const std::string& from, const std::string& to)
	{
		s.replace(s.find(from), from.size(), to);
		return s;
	}

	Plan solve(const Goal& goal, const ResolutionContext& frame, const Budget& budget = {})
	{
		Planner planner(goal, frame, budget, "t1", 30000);
		while (!planner.advance())
		{
		}
		return planner.result();
	}

	class RejectingPort final : public ResolutionPort
	{
		mutable std::optional<BoundStep> m_proposal;

	public:
		explicit RejectingPort(std::optional<BoundStep> proposal = {}) : m_proposal(std::move(proposal))
		{
		}

		Result<StrategyReport> probe(const StepRequest&, const ResolutionContext&) const override
		{
			return Error("PROBE_DENIED", "test");
		}

		Result<Decision> bind(const StepRequest&, const ResolutionContext&) const override
		{
			Decision out;
			if (m_proposal.has_value())
			{
				out.m_bound.emplace(std::move(*m_proposal));
				m_proposal.reset();
				return out;
			}
			out.m_report.m_reason = "BIND_DENIED";
			return out;
		}

		Result<RecheckReport> revalidate(const BoundStep&, const ResolutionContext&) const override
		{
			return RecheckReport{ "RECHECK_DENIED", {} };
		}
	};

	void test(int id)
	{
		Scenario scene = scenario("robot_c", "box");
		scene.m_two_sources = 27 == id || 29 == id;
		scene.m_pose = 10 != id && 19 != id && 38 != id;
		if (7 == id)
		{
			scene = scenario("robot_d", "bottle");
			scene.m_pose = false;
		}
		Budget budget;
		if (5 == id)
		{
			budget.m_capacity = 1;
		}
		Session s(scene, budget);
		Run& r = s.m_run;
		task::TaskManager& tasks = s.m_tasks;
		std::string json = scene.m_two_sources ? readFile("configs/task-two-sources.json") : delivery();
		Goal goal = checked(parseGoal(json));
		ResolutionContext frame = r.m_runtime.capture();
		auto submit = [&]()
		{
			return checked(tasks.submit(json, "one"));
		};
		auto success = [&]()
		{
			const View& v = s.run(json);
			require("SUCCEEDED" == v.m_state && Truth::True == v.m_goal.m_root.m_truth, v.m_state + " " + v.m_code);
		};
		switch (id)
		{
		case 1: {
			require(5 == goal.m_condition.m_children.size() && 3 == bindings(goal, frame.m_world).size(), "goal");
			require("Located" == checked(parseGoal(readFile("configs/task-locate.json"))).m_condition.m_op, "locate");
			break;
		}
		case 2: {
			for (const char* field : { "command", "device", "steps", "strategy", "source", "lease" })
			{
				require(!parseGoal("{\"" + std::string(field) + "\":1," + json.substr(1)).ok(), field);
			}
			require(!parseBudget("{}").ok() && !parseBudget(replace(readFile("configs/planning.json"), "128", "129")).ok(), "budget");
			break;
		}
		case 3: {
			require(!tasks.submit(delivery("heavy"), "x").ok(), "unauthorized");
			require("AMBIGUOUS_TARGET" == selectEntity({ { "Object", "a" }, { "Object", "b" } }).error().m_code, "ambiguous");
			require("REJECTED" == s.run(replace(json, "delivery", "other")).m_state, "zone");
			break;
		}
		case 4: {
			std::string task = submit();
			tasks.tick(1);
			require(task == checked(tasks.submit(" " + json, "one")), "running");
			const View& v = s.finish(task);
			size_t n = r.m_station.m_calls.size();
			require(task == submit() && n == r.m_station.m_calls.size() && 30000 == v.m_deadline, "duplicate");
			break;
		}
		case 5: {
			success();
			require("IDEMPOTENCY_CONFLICT" == tasks.submit(replace(json, "30000", "5000"), "test").error().m_code && "CAPACITY" == tasks.submit(json, "second").error().m_code, "capacity");
			break;
		}
		case 6: {
			std::string task = submit();
			checked(tasks.cancel(task));
			require("TASK_BUSY" == tasks.submit(json, "other").error().m_code, "busy");
			require("CANCELED" == s.finish(task).m_state, "cancel");
			break;
		}
		case 7: {
			json = readFile("configs/task-locate.json");
			success();
			require(1 == r.count("camera.capture") && r.m_station.m_tokens.empty(), "camera");
			break;
		}
		case 8: {
			s.change("delivery_pad");
			r.m_runtime.tick(250);
			s.change("delivery_pad");
			success();
			require(r.m_station.m_calls.empty(), "empty plan");
			break;
		}
		case 9: {
			Plan plan = solve(goal, frame);
			require(2 == plan.m_steps.size() && "source" == plan.m_steps.at(0).m_args.at("s").m_id && "delivery" == plan.m_steps.at(0).m_destination->m_id && "PlaceObject" == plan.m_steps.back().m_skill, "chain");
			success();
			break;
		}
		case 10: {
			Plan plan = solve(goal, frame);
			require(3 == plan.m_steps.size() && 21 == plan.m_cost, "deferred " + plan.m_code);
			success();
			require(0 == tasks.get("t1")->m_replans && 3 == tasks.get("t1")->m_history.size(), "locate");
			break;
		}
		case 11: {
			s.change("delivery_pad");
			success();
			require(0 == r.count("arm.move") && r.count("camera.capture") <= 3 && 0 < r.count("camera.capture"), "stability");
			break;
		}
		case 12: {
			r.m_station.m_script.push_back({ "open", "stuck", "s2" });
			require("BLOCKED" == s.run(json).m_state && 5 == r.count("arm.move"), "attached");
			break;
		}
		case 13: {
			require("SUCCEEDED" == r.pick().m_state, "held");
			Plan plan = solve(goal, r.m_runtime.capture());
			require(1 == plan.m_steps.size() && "JawPlace" == plan.m_methods.front(), "resume");
			require("SUCCEEDED" == r.place().m_state, "place");
			break;
		}
		case 14: {
			require("SUCCEEDED" == r.pick().m_state, "pick");
			ResolutionContext held = r.m_runtime.capture();
			held.m_carry->m_task = "other";
			require("FAILED" == solve(goal, held).m_status, "wrong owner");
			held.m_carry.reset();
			require("FAILED" == solve(goal, held).m_status, "missing");
			break;
		}
		case 15: {
			Plan plan = solve(goal, frame);
			require(!plan.m_steps.empty() && frame.m_world.m_revision == r.m_runtime.capture().m_world.m_revision && r.m_station.m_calls.empty() && !r.m_runtime.carry().has_value(), "prediction");
			break;
		}
		case 16: {
			require(!frame.m_catalog->byEffect({ "SupportedBy", false, { "Object", "Zone" } }).empty() && frame.m_catalog->byEffect({ "SupportedBy", false, { "Object", "Surface" } }).empty(), "signature");
			goal.m_surfaces.clear();
			require("READY" != solve(goal, frame).m_status, "domain");
			break;
		}
		case 17: {
			std::string constraint = R"("constraint":{"any":[{"not":{"not":{"pred":"Ready","args":[{"var":"r"}]}}},{"cmp":"gt","left":{"attr":"Mass","args":[{"var":"o"}]},"right":{"value":10,"unit":"kg"}}]},"kind")";
			json = replace(json, "\"kind\"", constraint);
			success();
			require(!parseGoal(replace(json, "kg", "m")).ok(), "units");
			break;
		}
		case 18: {
			json = replace(json, "\"kind\"", R"("constraint":{"pred":"Holding","args":[{"var":"r"},{"var":"o"}]},"kind")");
			require("FAILED" == s.run(json).m_state && r.m_station.m_calls.empty(), "contradiction");
			break;
		}
		case 19: {
			std::shared_ptr<CatalogSnapshot> catalog = std::make_shared<CatalogSnapshot>(*frame.m_catalog);
			SkillSpec& locate = catalog->m_skills.at("LocateObject");
			locate.m_pre = locate.m_effects;
			frame.m_catalog = catalog;
			Plan plan = solve(goal, frame);
			require(container::with(plan.m_reasons, std::string("CYCLIC_DEPENDENCY")) && plan.m_nodes < 128, "cycle");
			const Condition& holding = catalog->m_skills.at("PickUp").m_effects.front();
			require("Holding" == holding.m_op, "holding fixture");
			locate.m_pre = { holding };
			Plan loop = solve(goal, frame);
			require(loop.m_steps.empty() && loop.m_nodes < 128 && container::with(loop.m_reasons, std::string("CYCLIC_DEPENDENCY")), "locate requires pick requires locate");
			SkillSpec& cyclic = catalog->m_skills.emplace("CyclicLocate", locate).first->second;
			cyclic.m_id = "CyclicLocate";
			StrategySpec& cyclicMethod = catalog->m_strategies.emplace("CyclicVisual", catalog->m_strategies.at("VisualLocate")).first->second;
			cyclicMethod.m_id = "CyclicVisual";
			cyclicMethod.m_skill = cyclic.m_id;
			catalog->m_methods[cyclic.m_id] = { cyclicMethod.m_id };
			auto& producers = catalog->m_index.at({ "Located", false, { "Object" } });
			producers.insert(producers.begin(), SkillMatch{ cyclic.m_id, { "o" } });
			locate.m_pre.clear();
			Plan recovered = solve(goal, frame);
			require("READY" == recovered.m_status && 3 == recovered.m_steps.size() && "VisualLocate" == recovered.m_methods.front() && r.m_station.m_calls.empty(), "acyclic alternative");
			break;
		}
		case 20: {
			Plan plan = solve(goal, frame);
			budget.m_nodes = plan.m_nodes;
			require("READY" == solve(goal, frame, budget).m_status, "boundary");
			--budget.m_nodes;
			require("SEARCH_LIMIT" == solve(goal, frame, budget).m_code, "nodes");
			budget = Budget{};
			budget.m_depth = 1;
			require("SEARCH_LIMIT" == solve(goal, frame, budget).m_code, "depth");
			frame.m_budget = 1;
			require("SEARCH_LIMIT" == solve(goal, frame).m_code, "resolver");
			break;
		}
		case 21: {
			Plan plan = solve(goal, frame);
			require(20 == plan.m_cost && "JawPick" == plan.m_methods.at(0) && "JawPlace" == plan.m_methods.at(1), "cost");
			break;
		}
		case 22: {
			Scenario cup = scenario("robot_b", "plate");
			cup.m_no_off = true;
			Session broken(cup);
			require("FAILED" == broken.run(delivery("plate")).m_state && broken.m_run.m_station.m_tokens.empty(), "release");
			break;
		}
		case 23: {
			r.m_runtime.tick(600);
			success();
			require(r.count("camera.capture") > 12, "fresh");
			Scenario missing = scene;
			missing.m_mass.reset();
			Session other(missing);
			require("MISSING_EVIDENCE" == other.run(json).m_code && 3 == other.m_run.count("camera.capture"), "bounded evidence");
			break;
		}
		case 24: {
			for (const auto& key : keys(r.m_fixture))
			{
				if (key.ends_with("/arm_main"))
				{
					Lease lease = checked(r.m_resources.acquire("other", "arm", { { key, Access::Exclusive } }, 5000));
					require("RESOURCE_BUSY" == s.run(json).m_code && 2000 == r.m_runtime.now() && r.m_resources.release(lease), "wait");
					Session early(scene);
					Lease temporary = checked(early.m_run.m_resources.acquire("other", "arm", { { key, Access::Exclusive } }, 5000));
					std::string waiting = checked(early.m_tasks.submit(json, "waiting"));
					early.m_tasks.tick(100);
					require(early.m_run.m_resources.release(temporary) && "SUCCEEDED" == early.finish(waiting).m_state, "resume wait");
					break;
				}
			}
			require(1 == r.events("FAILED"), "waited");
			break;
		}
		case 25: {
			r.m_station.m_disconnect_after_bind = &r.m_runtime.log();
			success();
			require(nullptr == r.m_station.m_disconnect_after_bind && 3 == r.events("BIND"), "bind, rebind and place");
			require(1 == r.count("vacuum.on") && 0 == r.count("jaw.open") && 0 == tasks.get("t1")->m_replans, "rebind");
			break;
		}
		case 26: {
			r.m_station.m_script.push_back({ "lift", "disconnect" });
			const View& v = s.run(json);
			require("BLOCKED" == v.m_state && !v.m_isolated.empty() && 0 == r.count("vacuum.on") && !tasks.submit(json, "other").ok(), "lost");
			break;
		}
		case 27:
		case 29: {
			std::string task = submit();
			for (int i = 0; i < (27 == id ? 1 : 3); ++i)
			{
				s.publish(task);
				s.change(1 == i ? "source" : "alternate");
				tasks.tick(r.m_runtime.now());
			}
			const View& v = s.finish(task);
			if (27 == id)
			{
				require("SUCCEEDED" == v.m_state && 1 == v.m_replans && 3 == r.count("arm.move") / 2, "new source " + v.m_code);
			}
			else
			{
				require("SEARCH_LIMIT" == v.m_code && 2 == v.m_replans && r.m_station.m_calls.empty(), "bounded replans");
			}
			break;
		}
		case 28: {
			std::string task = submit();
			s.publish(task);
			s.change("source");
			const View& v = s.finish(task);
			require(0 == v.m_replans && "SUCCEEDED" == v.m_state, "refresh");
			break;
		}
		case 30: {
			r.m_station.m_script.push_back({ "close", "empty" });
			require("FAILED" == s.run(json).m_state && 1 == r.count("jaw.close") && 2 == r.count("arm.move"), "no repeat");
			break;
		}
		case 31: {
			std::string task = submit();
			tasks.tick(100);
			checked(tasks.cancel(task));
			require("CANCELED" == s.finish(task).m_state && 1 == r.m_station.m_stops, "cancel in flight");
			Session held(scene);
			std::string carrying = checked(held.m_tasks.submit(json, "held"));
			held.publish(carrying);
			held.m_tasks.tick(0);
			while (held.m_run.m_runtime.busy())
			{
				held.m_tasks.tick(held.m_run.m_runtime.wake());
			}
			require(held.m_run.m_runtime.carry().has_value(), "missing held boundary");
			checked(held.m_tasks.cancel(carrying));
			require("BLOCKED" == held.finish(carrying).m_state && 1 == held.m_run.count("jaw.open"), "cancel between steps");
			break;
		}
		case 32: {
			json = replace(json, "30000", "45");
			const View& v = s.run(json);
			require("SUCCEEDED" != v.m_state && 1 == r.count("arm.move") && 1 == r.m_station.m_stops, "deadline");
			break;
		}
		case 33: {
			r.m_station.m_no_ack = true;
			r.m_station.m_script.push_back({ "pre_grasp", "late" });
			require("BLOCKED" == s.run(json).m_state && !r.m_runtime.missing().empty(), "missing ack");
			Session independent(scene);
			independent.m_run.m_station.m_script.push_back({ "pre_grasp", "reject" });
			std::string task = checked(independent.m_tasks.submit(json, "independent"));
			independent.publish(task);
			independent.m_tasks.tick(0);
			independent.m_run.m_runtime.tick(0);
			independent.change("delivery_pad");
			independent.m_run.m_runtime.tick(250);
			independent.change("delivery_pad");
			const View& result = independent.finish(task);
			require("SUCCEEDED" == result.m_state && "FAILED" == result.m_history.at(0).m_state && Truth::True == result.m_goal.m_root.m_truth, "independent proof");
			break;
		}
		case 34: {
			r.m_station.m_script.push_back({ "transfer", "cancel", "s2" });
			const View& v = s.run(json);
			require("BLOCKED" == v.m_state, "blocked");
			uint64_t stop = r.m_runtime.stopId();
			require(!r.m_runtime.review(stop, "guest", true) && r.m_runtime.review(stop, "reviewer", true), "takeover");
			tasks.tick(r.m_runtime.now());
			require(!tasks.busy() && !r.m_runtime.canSwitch(), "review");
			break;
		}
		case 35: {
			Session other(scene);
			success();
			const View& v = other.run(json);
			require(v.m_events.size() == tasks.get("t1")->m_events.size() && other.m_run.m_station.m_calls.size() == r.m_station.m_calls.size(), "replay");
			break;
		}
		case 36: {
			success();
			std::vector<task::Event> events = checked(tasks.subscribe("t1", 0));
			require("TASK_TERMINAL" == events.back().m_type && !tasks.subscribe("t1", events.size() + 1).ok() && !tasks.cancel("t1").ok(), "terminal");
			break;
		}
		case 37: {
			for (int i = 1; i <= 3; ++i)
			{
				Request req = r.request("LocateObject", std::to_string(i));
				require("SUCCEEDED" == r.run(req).m_state, "locate");
				checked(r.m_runtime.submit(req));
			}
			require("MISSING_EVIDENCE" == r.run(r.request("LocateObject", "new-plan")).m_code && 3 == r.count("camera.capture") && 3 == r.m_runtime.samples("t1"), "shared observation cap");
			Authority grant = r.m_runtime.authority();
			grant.m_task = "t2";
			require(r.m_runtime.assign(grant) && "SUCCEEDED" == r.run(r.request("LocateObject", "1")).m_state && 1 == r.m_runtime.samples("t2"), "task isolation");
			break;
		}
		case 38: {
			r.m_station.m_script.push_back({ "pre_grasp", "reject", "s1", "", "move" });
			require("LOCAL_REJECTION" == r.pick().m_code && 1 == r.m_runtime.samples("t1"), "auxiliary observation");
			require("SUCCEEDED" == r.run(r.request("LocateObject", "s2")).m_state && 2 == r.m_runtime.samples("t1"), "shared locator");
			require("SUCCEEDED" == r.run(r.request("PickUp", "s3")).m_state && 3 == r.count("arm.move"), "unstarted command");
			require("SUCCEEDED" == r.run(r.request("PlaceObject", "s4")).m_state, "place");
			break;
		}
		case 39: {
			r.m_station.m_script.push_back({ "pre_grasp", "no_effect", "s1", "", "move" });
			require("SUCCEEDED" == s.run(json).m_state && 1 == r.events("RETRY") && 7 == r.count("arm.move"), "safe retry");
			require("RETRY_EXHAUSTED" == r.m_runtime.submit(r.request("PickUp", "changed")).error().m_code && 7 == r.count("arm.move"), "completed prefix");
			break;
		}
		case 40: {
			for (uint64_t i : { 1, 2 })
			{
				r.m_station.m_script.push_back({ "pre_grasp", "no_effect", "s1", "", "move", i });
			}
			require("RETRY_EXHAUSTED" == r.pick().m_code, "attempt limit");
			require("RETRY_EXHAUSTED" == r.m_runtime.submit(r.request("PickUp", "new-plan")).error().m_code && 2 == r.count("arm.move"), "attempt reset");
			break;
		}
		case 41: {
			require("SUCCEEDED" == r.run(r.request("LocateObject", "first")).m_state, "first");
			r.m_runtime.tick(3000);
			require("DEADLINE_EXCEEDED" == r.m_runtime.submit(r.request("LocateObject", "second")).error().m_code && 1 == r.m_runtime.samples("t1"), "skill deadline and health refresh");
			break;
		}
		case 42: {
			bool tested = false;
			for (const auto& key : keys(r.m_fixture))
			{
				if (key.ends_with("/arm_main"))
				{
					Lease lease = checked(r.m_resources.acquire("other", "arm", { { key, Access::Exclusive } }, 5000));
					require("RESOURCE_BUSY" == r.pick().m_code && 2000 == r.m_runtime.now(), "wait limit");
					const StepResult& again = r.run(r.request("PickUp", "again"));
					require("RESOURCE_BUSY" == again.m_code && 2000 == again.m_finished && r.m_station.m_calls.empty(), "renewed wait");
					require(r.m_resources.release(lease), "release");
					tested = true;
					break;
				}
			}
			require(tested, "arm");
			break;
		}
		case 43: {
			for (const char* object : { "box", "plate" })
			{
				Run other(scenario("robot_c", object));
				require("SUCCEEDED" == other.pick().m_state && "SUCCEEDED" == other.place().m_state, "delivery");
				_TyNames phases;
				for (const auto& row : other.m_runtime.log())
				{
					if ("START" == row.m_type && "0" == row.m_payload.at("samples"))
					{
						require("1" == row.m_payload.at("attempts"), "phase count");
						phases.insert(row.m_payload.at("phase"));
					}
				}
				require(container::with(phases, "engage") && container::with(phases, "release") && (("box" == std::string(object)) == container::with(phases, "prepare")), "tool-independent phases");
				other.check();
			}
			break;
		}
		case 44: {
			r.m_station.m_resolver = std::make_shared<RejectingPort>();
			require("PROBE_DENIED" == solve(goal, r.m_runtime.capture()).m_code, "planner query port");
			require("BIND_DENIED" == r.pick().m_code && r.m_station.m_calls.empty(), "executor binding port");
			Run check(scene);
			ResolutionContext ctx = check.m_runtime.capture();
			Decision proposal = checked(ctx.m_resolver->bind(check.request("PickUp", "s1").m_step, ctx));
			require(proposal.m_bound.has_value(), "test proposal");
			check.m_station.m_resolver = std::make_shared<RejectingPort>(*proposal.m_bound);
			require("BIND_DENIED" == check.pick().m_code && 1 == check.events("RECHECK") && check.m_station.m_calls.empty(), "executor recheck port");
			break;
		}
		default:
			require(false, "test");
		}
		r.check();
	}
}

int main(int argc, char** argv)
{
	try
	{
		if (2 != argc)
		{
			return 2;
		}
		robotmind::demo::test(std::stoi(argv[1]));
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

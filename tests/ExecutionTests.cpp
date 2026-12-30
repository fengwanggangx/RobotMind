#include "station.h"

namespace robotmind::demo
{
	namespace
	{
		void expect(bool ok, const std::string& label)
		{
			if (!ok)
			{
				throw Error("ASSERTION", label);
			}
			std::cout << "PASS " << label << "\n";
		}

		void outcome(const StepResult& result, const std::string& state, const std::string& code = "")
		{
			expect(state == result.m_state && (code.empty() || code == result.m_code), "wanted " + state + " " + code + ", got " + result.m_state + " " + result.m_code);
			if ("SUCCEEDED" == state)
			{
				expect(result.m_proof.has_value() && "VERIFIED" == result.m_proof->m_status, "missing post");
			}
		}

		void fault(Run& run, const std::string& stage, const std::string& kind, const std::string& step = "s1", const std::string& role = "", uint64_t occurrence = 1)
		{
			run.m_station.m_script.push_back({ stage, kind, step, "", role, occurrence });
		}

		void nominal(const Scenario& scene, bool jaw)
		{
			Run r(scene);
			outcome(r.pick(), "SUCCEEDED");
			expect(1 == r.events("PENDING") && 1 == r.events("HELD") && r.m_runtime.carry().has_value(), "handoff");
			CarryView carry = *r.m_runtime.carry();
			expect(2 == carry.m_retained.size() && 3 == r.count("arm.move") && 0 == r.count("vacuum.off") && (jaw ? 1 : 0) == r.count("jaw.open"), "pick only");
			r.m_runtime.tick(r.m_runtime.now() + 900);
			expect(carry.m_revision < r.m_runtime.carry()->m_revision && !r.m_runtime.latched(), "idle supervision");
			outcome(r.place(), "SUCCEEDED");
			expect(!r.m_runtime.carry().has_value() && 1 == r.events("RELEASING") && 1 == r.events("CLEARED") && 6 == r.count("arm.move"), "placement");
			expect((jaw ? 2 : 0) == r.count("jaw.open") && (jaw ? 1 : 0) == r.count("jaw.close") && (jaw ? 0 : 1) == r.count("vacuum.on") && (jaw ? 0 : 1) == r.count("vacuum.off"), "physical counts");
			for (const auto& cmd : r.m_station.m_calls)
			{
				if ("s2" == cmd.m_identity.m_step && cmd.m_effect.has_value())
				{
					expect(carry.m_roles.at(cmd.m_identity.m_role) == cmd.m_identity.m_endpoint && carry.m_lease == cmd.m_leases.at(1).m_id, "identity changed");
				}
			}
			r.check();
		}

		Lease occupy(Run& r)
		{
			for (const auto& key : keys(r.m_fixture))
			{
				if (key.ends_with("/arm_main"))
				{
					return checked(r.m_resources.acquire("other", "arm", { { key, Access::Exclusive } }, 5000));
				}
			}
			throw Error("TEST", "No arm");
		}

		void leases(int id)
		{
			RegistryScope scope{ 1, BodyId{ "body" }, 1, "config" };
			ResourceManager manager(scope, { "arm", "tool", "workspace", "camera", "alt" }, { { "group", { "tool", "alt" } } });
			_TyClaims claims{ { "arm", Access::Exclusive }, { "tool", Access::Exclusive }, { "workspace", Access::Exclusive } };
			_TyClaims read{ { "camera", Access::Read } };
			Lease first = checked(manager.acquire("task", "one", claims, 100));
			if (10 == id)
			{
				expect(!manager.acquire("other", "two", { { "alt", Access::Read }, { "camera", Access::Exclusive } }, 100).ok() && manager.view().m_records.at("camera").empty(), "group transaction");
				checked(manager.acquire("task", "r1", read, 100));
				checked(manager.acquire("task", "r2", read, 100));
				Run r({});
				Lease lease = occupy(r);
				outcome(r.pick(), "FAILED", "RESOURCE_BUSY");
				expect(2000 == r.m_runtime.now() && r.m_station.m_calls.empty() && r.m_resources.release(lease), "wait");
				r.check();
			}
			else if (11 == id)
			{
				Lease other = checked(manager.acquire("task", "other", read, 100));
				ResourceView view = checked(manager.project(first, claims));
				expect(view.m_records.at("arm").empty() && other.m_owner == view.m_records.at("camera").front().m_owner && !manager.project(first, read).ok(), "projection");
				first.m_tokens.at("arm")++;
				expect(!manager.project(first, claims).ok(), "stale projection");
			}
			else if (12 == id)
			{
				Lease old = first;
				expect(!manager.acquire("x", "x", claims, 10).ok(), "preempt before");
				Lease keep = checked(manager.transfer(first, { "arm", "tool" }, "carry"));
				expect(!manager.release(old) && manager.valid(keep) && keep.m_tokens.at("arm") != old.m_tokens.at("arm") && manager.release(first) && manager.release(first) && !manager.acquire("x", "x", claims, 100).ok(), "transfer");
			}
			else
			{
				manager.advance(100);
				expect(!manager.renew(first, 100) && !manager.release(first) && !manager.acquire("x", "x", claims, 100).ok(), "expiry");
				Run r({});
				r.m_station.m_no_renew = true;
				outcome(r.pick(), "BLOCKED", "STALE_LEASE");
				expect(!r.m_resources.isolated().empty(), "renew fail");
				Run inFlight({});
				checked(inFlight.m_runtime.submit(inFlight.request("PickUp", "s1")));
				inFlight.m_runtime.tick(1);
				inFlight.m_resources.advance(1200);
				expect(!inFlight.m_resources.isolated().empty(), "in flight expiry");
			}
		}

		void runCase(int id)
		{
			Scenario box = scenario("robot_c", "box"), plate = scenario("robot_b", "plate"), bottle = scenario("robot_a", "bottle"), camera = scenario("robot_d", "box");
			camera.m_pose = false;
			if (id >= 10 && id <= 13)
			{
				leases(id);
				return;
			}
			switch (id)
			{
			case 1: {
				Run r(camera);
				outcome(r.run(r.request("LocateObject", "s1")), "SUCCEEDED");
				expect(1 == r.count("camera.capture") && 1 == r.count("scene.observe") && r.m_station.m_tokens.empty(), "locate");
				r.check();
				break;
			}
			case 2: {
				for (const char* kind : { "epoch", "format", "camera", "old" })
				{
					Run r(camera);
					if ("old" == std::string_view(kind))
					{
						r.m_runtime.tick(700);
					}
					fault(r, "capture", kind);
					outcome(r.run(r.request("LocateObject", "s1")), "FAILED", "INVALID_FRAME");
					expect(0 == r.count("scene.observe"), kind);
					r.check();
				}
				break;
			}
			case 3:
				nominal(bottle, true);
				break;
			case 4:
				nominal(plate, false);
				break;
			case 5:
				nominal(box, true);
				break;
			case 6: {
				Run r(bottle);
				fault(r, "close", "empty");
				outcome(r.pick(), "FAILED", "NO_CONTACT");
				expect(2 == r.count("arm.move") && !r.m_runtime.carry().has_value(), "empty lift");
				r.check();
				Run s(bottle);
				fault(s, "lift", "supported");
				outcome(s.pick(), "BLOCKED", "POST_FAILED");
				s.check();
				break;
			}
			case 7: {
				Run r(plate);
				fault(r, "on", "unstable");
				outcome(r.pick(), "BLOCKED");
				expect(2 == r.count("arm.move"), "unstable lift");
				r.check();
				Run s(plate);
				outcome(s.pick(), "SUCCEEDED");
				fault(s, "off", "residual", "s2");
				outcome(s.place(), "BLOCKED", "RESIDUAL");
				expect(5 == s.count("arm.move"), "retreat");
				s.check();
				break;
			}
			case 8: {
				for (const char* kind : { "drop", "same", "old", "delayed" })
				{
					Run r(box);
					outcome(r.pick(), "SUCCEEDED");
					fault(r, "verify", kind, "s2", "capture", 2);
					if ("same" == std::string_view(kind))
					{
						fault(r, "verify", "same", "s2", "capture", 3);
					}
					outcome(r.place(), "BLOCKED");
					size_t supplements = 0;
					for (const auto& row : r.m_runtime.log())
					{
						if ("s2" == row.m_step && "verify" == row.m_stage && "SUPPLEMENT" == row.m_type)
						{
							++supplements;
						}
					}
					expect(supplements <= 2 && r.m_station.m_windows.back().m_deadline - r.m_station.m_windows.back().m_after <= 1500, "window");
					r.check();
				}
				break;
			}
			case 9: {
				for (const char* kind : { "stuck", "floating" })
				{
					Run r(box);
					outcome(r.pick(), "SUCCEEDED");
					fault(r, "open", kind, "s2");
					outcome(r.place(), "BLOCKED");
					expect(5 == r.count("arm.move"), "unsafe retreat");
					r.check();
				}
				break;
			}
			case 14: {
				Run r(box);
				r.m_station.m_disconnect_after_bind = &r.m_runtime.log();
				outcome(r.pick(), "SUCCEEDED");
				expect(0 == r.count("jaw.open") && 1 == r.count("vacuum.on") && 2 == r.events("BIND"), "rebind");
				r.check();
				break;
			}
			case 15: {
				Run r(box);
				fault(r, "lift", "disconnect");
				outcome(r.pick(), "BLOCKED", "DEVICE_LOST");
				expect("UNCERTAIN" == r.m_runtime.carry()->m_state && !r.m_resources.isolated().empty() && 0 == r.count("vacuum.on"), "lost tool");
				r.check();
				break;
			}
			case 16: {
				Run r(box);
				fault(r, "pre_grasp", "late");
				outcome(r.pick(), "FAILED", "COMMAND_TIMEOUT");
				r.m_runtime.tick(1500);
				expect(1 == r.count("arm.move") && 1 == r.events("LATE") && 1 == r.m_station.m_stops, "late");
				r.check();
				break;
			}
			case 17: {
				Run r(box);
				Lease other = occupy(r);
				checked(r.m_runtime.submit(r.request("PickUp", "s1")));
				r.m_runtime.tick(100);
				expect(r.m_runtime.cancel("t1", "s1"), "cancel");
				r.m_runtime.tick(101);
				outcome(*r.m_runtime.get("t1", "s1"), "CANCELED");
				expect(r.m_resources.release(other) && 0 == r.m_station.m_stops, "wait cancel");
				Run s(box);
				fault(s, "pre_grasp", "cancel");
				outcome(s.pick(), "CANCELED");
				expect(1 == s.m_station.m_cancels && s.events("STILL") > 1, "cancel in flight");
				s.check();
				Run t(box);
				outcome(t.pick(), "SUCCEEDED");
				checked(t.m_runtime.submit(t.request("PlaceObject", "s2")));
				expect(t.m_runtime.cancel("t1", "s2"), "cancel carry");
				t.m_runtime.tick(t.m_runtime.now() + 25);
				outcome(*t.m_runtime.get("t1", "s2"), "BLOCKED");
				expect("HELD" == t.m_runtime.carry()->m_state, "preserve held");
				break;
			}
			case 18: {
				Run r(box);
				outcome(r.pick(), "SUCCEEDED");
				expect(!r.m_runtime.canSwitch(), "switch held");
				outcome(r.place(), "SUCCEEDED");
				expect(r.m_runtime.canSwitch(), "switch free");
				Run other(bottle);
				expect(!other.m_runtime.replay(r.m_station.m_calls.front()).ok() && other.m_station.m_calls.empty(), "stale command");
				expect(!other.m_fixture.m_sensor->ingest({ r.m_fixture.m_scope, 2, 1, 500, { { { "identity" }, false } } }, 1).ok(), "stale scope");
				break;
			}
			case 19: {
				for (const char* kind : { "ready", "lost" })
				{
					Run r(box);
					fault(r, "pre_grasp", kind);
					const StepResult& result = r.pick();
					expect("SUCCEEDED" != result.m_state && 1 == r.m_station.m_stops && 1 == r.count("arm.move"), "hold lost");
					r.check();
				}
				break;
			}
			case 20: {
				Run r(box);
				outcome(r.pick(), "SUCCEEDED");
				fault(r, "transfer", "monitor", "s2");
				outcome(r.place(), "BLOCKED", "HOLD_LOST");
				expect(4 == r.count("arm.move"), "missing monitor");
				r.check();
				Run s(box);
				outcome(s.pick(), "SUCCEEDED");
				outcome(s.place(), "SUCCEEDED");
				expect(s.events("SUPPLEMENT") >= 4, "two samples");
				break;
			}
			case 21: {
				Run r(box);
				r.m_station.m_no_ack = true;
				fault(r, "pre_grasp", "stop");
				outcome(r.pick(), "BLOCKED");
				expect(r.m_runtime.latched() && 1 == r.events("LATE") && 1 == r.events("STOP_UNCONFIRMED") && !r.m_runtime.missing().empty() && !r.m_resources.isolated().empty(), "stop priority");
				r.check();
				break;
			}
			case 22: {
				Run r(box);
				fault(r, "pre_grasp", "stop");
				outcome(r.pick(), "FAILED");
				uint64_t stop = r.m_runtime.stopId();
				expect(!r.m_runtime.reset(stop, "guest") && !r.m_runtime.reset(stop - 1, "supervisor") && r.m_runtime.reset(stop, "supervisor"), "reset");
				r.m_runtime.tick(1000);
				expect(1 == r.count("arm.move") && !r.m_runtime.latched(), "no resume");
				break;
			}
			case 23: {
				Run r(box);
				Request req = r.request("PickUp", "s1");
				checked(r.m_runtime.submit(req));
				r.m_runtime.tick(1);
				checked(r.m_runtime.submit(req));
				Command cmd = r.m_station.m_calls.front();
				expect("IN_FLIGHT" == checked(r.m_runtime.replay(cmd)), "in flight");
				outcome(r.run(req), "SUCCEEDED");
				expect("SUCCEEDED" == checked(r.m_runtime.replay(cmd)), "cached");
				cmd.m_args.clear();
				req.m_step.m_deadline--;
				expect(!r.m_runtime.replay(cmd).ok() && !r.m_runtime.submit(req).ok() && 3 == r.count("arm.move"), "conflict");
				r.check();
				break;
			}
			case 24: {
				Run r(box);
				fault(r, "pre_grasp", "mass");
				outcome(r.pick(), "FAILED", "OUT_OF_RANGE");
				expect(0 == r.count("jaw.open"), "limit");
				Run s(box);
				fault(s, "pre_grasp", "reject");
				outcome(s.pick(), "FAILED", "LOCAL_REJECTION");
				expect(s.m_station.m_calls.empty() && 1 == s.m_station.m_windows.size(), "local");
				Run t(box);
				t.m_station.m_authority.m_zones.clear();
				expect(!t.m_runtime.submit(t.request("PickUp", "s1")).ok(), "zone");
				Run u(box);
				fault(u, "pre_grasp", "revoke");
				outcome(u.pick(), "FAILED", "PERMISSION_DENIED");
				expect(1 == u.count("arm.move"), "revoke");
				break;
			}
			case 25: {
				Run r(box);
				fault(r, "pre_grasp", "noise");
				outcome(r.pick(), "SUCCEEDED");
				expect(2 == r.events("DUPLICATE") && 1 == r.events("FOREIGN"), "order");
				Run s(box);
				fault(s, "pre_grasp", "invalid");
				outcome(s.pick(), "FAILED", "INVALID_OUTPUT");
				expect(1 == s.m_station.m_stops, "protocol");
				expect("CLOSED" == checked(s.m_runtime.replay(s.m_station.m_calls.front())), "invalid output must not replay as success");
				break;
			}
			case 26: {
				Run r(box);
				outcome(r.pick(), "SUCCEEDED");
				outcome(r.place(), "SUCCEEDED");
				expect(9 == r.m_station.m_tokens.size() && 9 == r.m_station.m_windows.size(), "windows");
				for (size_t index : { 3, 7 })
				{
					const VerificationWindow& window = r.m_station.m_windows.at(index);
					Result<VerificationReport> result = r.m_fixture.m_model.verify(window, {}, {}, r.m_runtime.now());
					expect(!result.ok() && "WINDOW_SUPERSEDED" == result.error().m_code, "superseded");
				}
				break;
			}
			case 27: {
				Run r(box);
				fault(r, "pre_grasp", "no_effect", "s1", "move");
				fault(r, "pre_grasp", "no_effect", "s1", "move", 2);
				outcome(r.pick(), "FAILED", "RETRY_EXHAUSTED");
				expect(2 == r.count("arm.move") && 1 == r.events("RETRY"), "retry");
				r.check();
				Run s(box);
				fault(s, "verify", "drop", "s1", "capture");
				outcome(s.pick(), "BLOCKED");
				expect(2 == s.events("SUPPLEMENT"), "supplement");
				break;
			}
			case 28: {
				Run r(box);
				fault(r, "pre_grasp", "slow");
				outcome(r.pick(), "SUCCEEDED");
				expect(r.events("REFRESH") >= 3, "refresh");
				Run s(box);
				s.m_station.m_disable_refresh = true;
				fault(s, "pre_grasp", "slow");
				expect("SUCCEEDED" != s.pick().m_state && 1 == s.m_station.m_stops, "expired");
				break;
			}
			case 29: {
				Run r(box);
				outcome(r.pick(), "SUCCEEDED");
				fault(r, "transfer", "cancel", "s2");
				outcome(r.place(), "BLOCKED");
				uint64_t stopId = r.m_runtime.stopId();
				expect(!r.m_runtime.review(stopId, "guest", true) && !r.m_runtime.review(stopId, "reviewer", false) && r.m_runtime.review(stopId, "reviewer", true), "review");
				outcome(*r.m_runtime.get("t1", "s2"), "CANCELED");
				expect(!r.m_resources.isolated().empty() && !r.m_runtime.canSwitch(), "external ownership");
				Run s(box);
				fault(s, "pre_grasp", "overflow");
				outcome(s.pick(), "BLOCKED");
				expect(s.m_runtime.review(s.m_runtime.stopId(), "reviewer", false), "fresh free evidence");
				outcome(*s.m_runtime.get("t1", "s1"), "FAILED", "QUEUE_OVERFLOW");
				expect(s.m_resources.isolated().empty() && s.m_runtime.latched(), "review must not reset");
				break;
			}
			case 30: {
				Run r(box);
				fault(r, "pre_grasp", "overflow");
				outcome(r.pick(), "BLOCKED", "QUEUE_OVERFLOW");
				Run s(box);
				s.m_station.m_no_ack = true;
				checked(s.m_runtime.submit(s.request("PickUp", "s1")));
				s.m_runtime.tick(1);
				s.m_runtime.shutdown();
				s.m_runtime.tick(1200);
				expect(!s.m_runtime.missing().empty() && !s.m_runtime.canSwitch(), "shutdown");
				Run clean(box);
				clean.m_runtime.shutdown();
				clean.m_runtime.tick(100);
				expect(clean.m_runtime.closed() && !s.m_runtime.closed(), "confirmed close");
				Run t(box);
				Events ev;
				ev.m_replies.push_back({ s.m_station.m_calls.front().m_identity, 1, 1, "SUCCEEDED", "APPLIED", true });
				t.m_station.inject(1, std::move(ev));
				t.m_runtime.tick(5);
				expect(1 == t.events("FOREIGN") && t.m_station.m_calls.empty(), "restart");
				break;
			}
			case 31: {
				Run r(box), s(box);
				fault(r, "lift", "disconnect");
				fault(s, "lift", "disconnect");
				outcome(r.pick(), "BLOCKED");
				outcome(s.pick(), "BLOCKED");
				const auto& a = r.m_runtime.log();
				const auto& b = s.m_runtime.log();
				expect(a.size() == b.size(), "log size");
				for (size_t i = 0; i < a.size(); ++i)
				{
					expect(a[i].m_type == b[i].m_type && a[i].m_now == b[i].m_now && a[i].m_payload == b[i].m_payload && a[i].m_command == b[i].m_command, "replay");
				}
				break;
			}
			case 32: {
				std::string json = readFile("configs/execution.json");
				for (const char* extra : { "\"bad\":1,", "\"revision\":1," })
				{
					std::string bad = json;
					bad.insert(1, extra);
					expect(!parseConfig(bad).ok(), "schema");
				}
				Config cfg;
				cfg.m_renew = cfg.m_lease;
				expect(!cfg.valid(), "lease cadence");
				cfg = Config{};
				cfg.m_retries = 2;
				expect(!cfg.valid(), "retry budget");
				{
					Config runCfg = checked(parseConfig(readFile("configs/execution.json")));
					Fixture fix(box);
					Station station(fix, runCfg);
					ResourceManager resources(fix.m_profile.m_scope, keys(fix));
					bool rejected = false;
					try
					{
						Runtime invalid(station, resources, runCfg, fix.m_profile, fix.m_catalog, INT64_MAX);
					}
					catch (const Error& err)
					{
						rejected = "INVALID_CONFIG" == err.m_code;
					}
					expect(rejected, "runtime clock overflow");
				}
				nominal(box, true);
				rapidjson::Document strategies = parse(readFile("configs/strategies.json"));
				auto& alloc = strategies.GetAllocator();
				for (auto& item : strategies["strategies"].GetArray())
				{
					std::string methodId = json::text(item["id"]);
					if ("VisualLocate" == methodId)
					{
						item["id"].SetString("CameraLocate", alloc);
						item.AddMember("method_template", "VisualLocate", alloc);
						const char* names[] = { "image", "detect", "transform", "confirm" };
						auto stages = item["stages"].GetArray();
						for (rapidjson::SizeType i = 0; i < stages.Size(); ++i)
						{
							stages[i]["id"].SetString(names[i], alloc);
							if (stages[i].HasMember("frame_from"))
							{
								stages[i]["frame_from"].SetString("image.frame", alloc);
							}
						}
					}
					else if ("JawPick" == methodId || "JawPlace" == methodId)
					{
						for (auto& stage : item["stages"].GetArray())
						{
							std::string custom = "custom_" + json::text(stage["id"]);
							stage["id"].SetString(custom.c_str(), static_cast<rapidjson::SizeType>(custom.size()), alloc);
						}
					}
				}
				rapidjson::StringBuffer buffer;
				rapidjson::Writer<rapidjson::StringBuffer> writer(buffer);
				strategies.Accept(writer);
				std::shared_ptr<const CatalogSnapshot> customCatalog = std::make_shared<const CatalogSnapshot>(checked(compileCatalog(readFile("configs/skills.json"), buffer.GetString())));
				Scenario blind = box;
				blind.m_pose = false;
				auto execWith = [&](const Scenario& sc)
				{
					Config runCfg = checked(parseConfig(readFile("configs/execution.json")));
					Fixture fix(sc);
					Station station(fix, runCfg);
					ResourceManager resources(fix.m_profile.m_scope, keys(fix));
					Runtime runtime(station, resources, runCfg, fix.m_profile, customCatalog);
					auto runStep = [&](const std::string& skill, const std::string& step) -> const StepResult&
					{
						StepRequest req = fix.request(skill);
						req.m_step = step;
						req.m_deadline = runCfg.m_task;
						req.m_task = station.m_authority.m_task;
						checked(runtime.submit({ req, req.m_id + "." + step, station.m_authority.m_ref }));
						while (runtime.busy())
						{
							runtime.tick(runtime.now() + 10);
						}
						return *runtime.get(req.m_task, req.m_step);
					};
					const StepResult& located = runStep("LocateObject", "s0");
					outcome(located, "SUCCEEDED");
					expect("CameraLocate" == located.m_method && Truth::True == checked(fix.m_model.snapshot(runtime.now())).find({ "Located" }).truth(), "renamed locate");
					expect(std::any_of(station.m_calls.begin(), station.m_calls.end(), [](const Command& cmd)
					{
						return "image" == cmd.m_identity.m_stage;
					}),
					    "custom locate stage id");
				};
				execWith(blind);
				{
					Config runCfg = checked(parseConfig(readFile("configs/execution.json")));
					Fixture fix(blind);
					Station station(fix, runCfg);
					ResourceManager resources(fix.m_profile.m_scope, keys(fix));
					Runtime runtime(station, resources, runCfg, fix.m_profile, customCatalog);
					auto runStep = [&](const std::string& skill, const std::string& step) -> const StepResult&
					{
						StepRequest req = fix.request(skill);
						req.m_step = step;
						req.m_deadline = runCfg.m_task;
						req.m_task = station.m_authority.m_task;
						checked(runtime.submit({ req, req.m_id + "." + step, station.m_authority.m_ref }));
						while (runtime.busy())
						{
							runtime.tick(runtime.now() + 10);
						}
						return *runtime.get(req.m_task, req.m_step);
					};
					const StepResult& picked = runStep("PickUp", "s1");
					outcome(picked, "SUCCEEDED");
					expect("JawPick" == picked.m_method && runtime.carry().has_value() && "HELD" == runtime.carry()->m_state, "custom stage pick");
					const StepResult& placed = runStep("PlaceObject", "s2");
					outcome(placed, "SUCCEEDED");
					expect("JawPlace" == placed.m_method && !runtime.carry().has_value(), "custom stage place");
					auto hasStage = [&](const std::string& name)
					{
						return std::any_of(station.m_calls.begin(), station.m_calls.end(), [&](const Command& cmd)
						{
							return name == cmd.m_identity.m_stage;
						});
					};
					expect(hasStage("image") && hasStage("custom_pre_grasp") && hasStage("custom_lift") && hasStage("custom_transfer") && hasStage("custom_retreat"), "custom stage ids recorded");
				}
				break;
			}
			default:
				throw Error("TEST", "Unknown case");
			}
		}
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
		robotmind::demo::runCase(std::stoi(argv[1]));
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

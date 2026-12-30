#include "fixture.h"
#include <robotmind/common/numeric.h>
#include <source_location>
using namespace robotmind;
using namespace robotmind::fixture;

namespace
{
	void check(bool valid, std::source_location at = std::source_location::current())
	{
		require(valid, "line " + std::to_string(at.line()));
		std::cout << "PASS S line " << at.line() << "\n";
	}

	std::string replaceField(std::string value, const std::string& from, const std::string& to)
	{
		size_t where = value.find(from);
		check(std::string::npos != where);
		value.replace(where, from.size(), to);
		return value;
	}

	Decision decide(const Scenario& cfg)
	{
		Fixture f(cfg);
		return checked(StrategyResolver{}.bind(f.request(), f.context()));
	}

	void withdraw(Fixture& f, ResolutionContext& ctx)
	{
		const CapabilityQuery& view = *ctx.m_frame;
		checked(f.m_runtime.withdrawProvider({ view.scope(), "jaw_provider", view.providers().at("jaw_provider"), view.structureRevision() }, 200));
		ctx.m_frame = makeQuery(checked(f.m_runtime.captureResolutionFrame(200)));
	}

	void test(int n)
	{
		Scenario a{ "a" }, b{ "b" }, c{ "c" };
		std::string skills = readFile("configs/skills.json"), methods = readFile("configs/strategies.json");
		Fixture f(c);
		ResolutionContext ctx = f.context();
		StepRequest req = f.request();
		auto bind = [&]()
		{
			return checked(ctx.m_resolver->bind(req, ctx));
		};
		Decision initial = bind();
		check(initial.m_bound.has_value());
		const BoundStep& step = *initial.m_bound;
		auto recheck = [&]()
		{
			return checked(ctx.m_resolver->revalidate(step, ctx)).m_status;
		};
		std::string prefix = "robot_c/1/device/";
		Occupant other{ "other", "lease2", Access::Exclusive, 900 };
		switch (n)
		{
		case 1: {
			for (const auto& bad : std::vector<std::string>{
			         replaceField(skills, "\"revision\"", "\"revision\":1,\"revision\""),
			         replaceField(skills, "\"var\": \"r\"", "\"var\": \"missing\""),
			         replaceField(skills, "\"expected_effects\": [", R"("expected_effects": [{"not":{"pred":"Located","args":[{"var":"o"}]}},)"),
			         replaceField(skills, "\"post\": [", R"("post": [{"pred":"Ready","args":[{"var":"r"}]},)") })
			{
				Result<CatalogSnapshot> out = compileCatalog(bad, methods);
				check(!out.ok() && !out.error().m_path.empty());
			}
			check("VALID" == recheck());
			break;
		}
		case 2: {
			for (const auto& [from, to] : std::vector<std::pair<std::string, std::string>>{ { "\"skill_version\": 1", "\"skill_version\": 2" }, { "camera.capture", "arm.move" }, { "capture.frame", "later.frame" }, { "submit_verify", "capture" }, { "observe_only", "retry" }, { "JawPlace", "VacuumPlace" }, { "frame_compatible", "unknown" } })
			{
				check(!compileCatalog(skills, replaceField(methods, from, to)).ok());
			}
			break;
		}
		case 3: {
			const CatalogSnapshot& catalog = *ctx.m_catalog;
			check("PickUp" == catalog.byEffect({ "Holding", false, { "Body", "Object" } }).at(0).m_id);
			check("PlaceObject" == catalog.byEffect({ "Holding", true, { "Body", "Object" } }).at(0).m_id);
			check("o" == catalog.byEffect({ "Located", false, { "Object" } }).at(0).m_variables.at(0));
			check(catalog.byEffect({ "Holding", true, { "Object", "Body" } }).empty());
			check(2 == catalog.forSkill("PickUp", 1).size() && catalog.forSkill("PickUp", 2).empty());
			rapidjson::Document doc = parse(skills);
			doc["skills"][0].Swap(doc["skills"][2]);
			rapidjson::StringBuffer buffer;
			rapidjson::Writer<rapidjson::StringBuffer> writer(buffer);
			doc.Accept(writer);
			CatalogSnapshot reordered = checked(compileCatalog(buffer.GetString(), methods));
			check("PlaceObject" == reordered.byEffect({ "Holding", true, { "Body", "Object" } }).at(0).m_id);
			break;
		}
		case 4: {
			StepRequest bad = req;
			bad.m_args["o"].m_kind = "Body";
			check(!ctx.m_resolver->probe(bad, ctx).ok());
			bad = req;
			bad.m_args["o"].m_id = "wrong";
			check(!ctx.m_resolver->probe(bad, ctx).ok());
			bad = req;
			bad.m_destination.reset();
			check("DESTINATION_REQUIRED" == ctx.m_resolver->bind(bad, ctx).error().m_code);
			bad = req;
			bad.m_deadline = 200;
			check("DEADLINE_EXCEEDED" == ctx.m_resolver->bind(bad, ctx).error().m_code);
			break;
		}
		case 5: {
			Scenario d{ "d" };
			d.m_pose = false;
			Fixture locate(d);
			req = locate.request("LocateObject");
			ctx = locate.context();
			Decision result = bind();
			check("VisualLocate" == result.m_bound.value().m_binding.m_strategy);
			check(1 == result.m_bound->m_binding.m_deferred.size() && 2 == result.m_bound->m_binding.m_inputs.at("observe").size());
			ctx.m_profile.m_input = "wrong";
			check("FRAME_MISMATCH" == bind().m_report.m_reason);
			break;
		}
		case 6: {
			for (bool major : { true, false })
			{
				CatalogSnapshot cat = *ctx.m_catalog;
				DefinitionKey& key = cat.m_strategies.at("JawPick").m_roles.at("close");
				if (major)
				{
					key.m_major = 2;
				}
				else
				{
					key.m_minor = 1;
				}
				ctx.m_catalog = std::make_shared<const CatalogSnapshot>(std::move(cat));
				Decision result = bind();
				check("VacuumPick" == result.m_bound.value().m_binding.m_strategy);
				check(container::with(result.m_report.m_combinations.front().m_failures, std::string("VERSION_MISMATCH")));
			}
			break;
		}
		case 7: {
			a.m_extra = true;
			Decision result = decide(a);
			check(5 == result.m_report.m_combinations.size());
			size_t matched = 0;
			for (const auto& row : result.m_report.m_combinations)
			{
				if ("ELIGIBLE" == row.m_status)
				{
					++matched;
					check(row.m_roles.at("open").m_key.m_provider_id == row.m_roles.at("close").m_key.m_provider_id);
				}
			}
			check(2 == matched);
			const _TyRoles& roles = result.m_bound.value().m_binding.m_roles;
			check(roles.at("open").m_key.m_provider_id == roles.at("close").m_key.m_provider_id);
			a.m_split = true;
			check("TOOL_MISMATCH" == decide(a).m_report.m_reason);
			break;
		}
		case 8: {
			Fixture arm(a);
			ctx = arm.context();
			req = arm.request();
			Chain& chain = ctx.m_profile.m_chains.at("gripper_main");
			chain.m_arm = "other";
			check("CHAIN_MISMATCH" == bind().m_report.m_reason);
			chain.m_arm = "arm_main";
			chain.m_tcp.clear();
			check("TCP_MISSING" == bind().m_report.m_reason);
			chain.m_tcp = "jaw_tcp";
			chain.m_combined = 0;
			check("LIMIT_MISSING" == bind().m_report.m_reason);
			chain.m_combined = 1;
			WorldConfig cfg = *ctx.m_world.m_config;
			cfg.m_edges.emplace("moving", Edge{ Pose{ {}, { 0, 0, 0, 1 }, "table", 1 }, true });
			cfg.m_zones.at("delivery").m_frame = "moving";
			ctx.m_world.m_config = std::make_shared<const WorldConfig>(std::move(cfg));
			check("NEED_OBSERVATION" == bind().m_report.m_status);
			a.m_pose = false;
			check("NEED_OBSERVATION" == decide(a).m_report.m_status);
			Fixture customFrame(c);
			ctx = customFrame.context();
			ctx.m_profile.m_base_frame = "chassis_root";
			req = customFrame.request();
			Decision framed = bind();
			check(framed.m_bound.has_value() && "chassis_root" == std::get<std::string>(std::get<_TyValues>(framed.m_bound->m_binding.m_inputs.at("pre_grasp").front().m_value.m_value).at("frame_id").m_value));
			break;
		}
		case 9: {
			a.m_mass = 1;
			for (double width : { 0.02, 0.10, 0.019, 0.101 })
			{
				a.m_width = width;
				check((width >= 0.02 && width <= 0.1) == decide(a).m_bound.has_value());
			}
			a.m_width = 0.06;
			a.m_mass = 1.001;
			check("OUT_OF_RANGE" == decide(a).m_report.m_reason);
			break;
		}
		case 10: {
			a.m_width.reset();
			b.m_width.reset();
			c.m_mass.reset();
			check(decide(b).m_bound.has_value());
			check("NEED_OBSERVATION" == decide(a).m_report.m_status);
			check("NEED_OBSERVATION" == decide(c).m_report.m_status);
			break;
		}
		case 11: {
			a.m_supported = false;
			check("PRECONDITION_FAILED" == decide(a).m_report.m_reason);
			_TyFacts facts = *ctx.m_world.m_facts;
			facts[{ "Graspable" }] = Fact{};
			facts[{ "Graspable" }].m_reason = "CONFLICT";
			facts[{ "Suctionable" }] = Fact{};
			ctx.m_world.m_facts = std::make_shared<const _TyFacts>(std::move(facts));
			check("NEED_OBSERVATION" == bind().m_report.m_status);
			ctx.m_world = checked(f.m_model.snapshot(600));
			ctx.m_frame = makeQuery(checked(f.m_runtime.captureResolutionFrame(600)));
			check("NEED_OBSERVATION" == bind().m_report.m_status);
			break;
		}
		case 12: {
			ctx.m_profile.m_reach = 0.41;
			check("UNREACHABLE" == bind().m_report.m_reason);
			ctx.m_profile.m_reach = 0.8;
			ctx.m_profile.m_coverage.erase("delivery");
			check(!bind().m_bound.has_value());
			a.m_allowed = false;
			check("PLACEMENT_DENIED" == decide(a).m_report.m_reason);
			b.m_no_off = true;
			check("NO_RELEASE_PATH" == decide(b).m_report.m_reason);
			break;
		}
		case 13: {
			check("JawPlace" == step.m_binding.m_release);
			req = f.request("PlaceObject");
			check("CARRY_REQUIRED" == bind().m_report.m_reason);
			break;
		}
		case 14: {
			auto& records = ctx.m_resources.m_records;
			records.at(prefix + "arm_main").push_back(other);
			check("WAIT_RESOURCE" == bind().m_report.m_status && "WAIT_RESOURCE" == recheck());
			records.at(prefix + "arm_main").clear();
			other.m_access = Access::Read;
			records.at(prefix + "camera_front").push_back(other);
			check("VALID" == recheck());
			check(Access::Exclusive == step.m_binding.m_acquire.at(prefix + "gripper_main") && 5 == step.m_binding.m_acquire.size());
			records.erase(prefix + "arm_main");
			check("NEED_OBSERVATION" == bind().m_report.m_status);
			break;
		}
		case 15: {
			ctx.m_resources.m_records.at(prefix + "gripper_main").push_back(other);
			check("VacuumPick" == bind().m_bound.value().m_binding.m_strategy);
			ctx.m_resources.m_records.at(prefix + "vacuum_main").push_back(other);
			check("WAIT_RESOURCE" == bind().m_report.m_status);
			break;
		}
		case 16: {
			CatalogSnapshot cat = *ctx.m_catalog;
			cat.m_strategies.at("VacuumPick").m_cost = 10;
			ctx.m_catalog = std::make_shared<const CatalogSnapshot>(std::move(cat));
			check("JawPick" == bind().m_bound.value().m_binding.m_strategy);
			ctx.m_budget = 7;
			Decision partial = bind();
			check("SEARCH_LIMIT" == partial.m_report.m_status && !partial.m_bound.has_value() && partial.m_report.m_incomplete);
			break;
		}
		case 17: {
			_TyFacts facts = *ctx.m_world.m_facts;
			++facts[{ "Suctionable" }].m_revision;
			ctx.m_world.m_facts = std::make_shared<const _TyFacts>(facts);
			check("VALID" == recheck());
			++facts[{ "Mass" }].m_revision;
			ctx.m_world.m_facts = std::make_shared<const _TyFacts>(std::move(facts));
			check("DEPENDENCY_CHANGED" == recheck());
			ctx.m_world.m_now = step.m_binding.m_until;
			check("EXPIRED" == recheck());
			break;
		}
		case 18: {
			++ctx.m_world.m_scope.m_epoch;
			check("SCOPE_CHANGED" == recheck());
			--ctx.m_world.m_scope.m_epoch;
			++ctx.m_profile.m_revision;
			check("SCOPE_CHANGED" == recheck());
			Fixture fresh(c);
			ctx = fresh.context();
			check("SCOPE_CHANGED" == recheck());
			break;
		}
		case 19: {
			withdraw(f, ctx);
			check("REQUIRED_BINDING_LOST" == recheck());
			check("VacuumPick" == bind().m_bound.value().m_binding.m_strategy);
			break;
		}
		case 20: {
			Fixture held(c);
			ctx = held.context(&step.m_binding);
			req = held.request("PlaceObject");
			check("JawPlace" == bind().m_bound.value().m_binding.m_strategy);
			CarryView original = *ctx.m_carry;
			ctx.m_carry->m_task = "different";
			check(!bind().m_bound.has_value());
			ctx.m_carry = original;
			ctx.m_carry->m_until = 200;
			check(!bind().m_bound.has_value());
			ctx.m_carry = original;
			ctx.m_carry->m_state = "UNCERTAIN";
			check(!bind().m_bound.has_value());
			ctx.m_carry = original;
			withdraw(held, ctx);
			Decision lost = bind();
			check(!lost.m_bound.has_value() && "REQUIRED_BINDING_LOST" == lost.m_report.m_reason && original == ctx.m_carry.value());
			break;
		}
		case 21: {
			StrategyReport report = checked(ctx.m_resolver->probe(req, ctx));
			check(report.m_selected == initial.m_report.m_selected && report.m_nodes == initial.m_report.m_nodes);
			check(step.m_binding.m_roles == bind().m_bound.value().m_binding.m_roles);
			check(ctx.m_frame->revision() == f.m_runtime.snapshot()->revision() && ctx.m_world.m_revision == checked(f.m_model.snapshot(200)).m_revision && !ctx.m_carry.has_value());
			for (const auto& [id, items] : ctx.m_resources.m_records)
			{
				check(items.empty());
			}
			break;
		}
		case 22: {
			a.m_extra = true;
			Decision first = decide(a);
			a.m_reverse = true;
			Decision second = decide(a);
			check("alternate_jaw" == first.m_bound.value().m_binding.m_roles.at("close").m_key.m_provider_id);
			const CombinationReport& before = first.m_bound->m_binding;
			const CombinationReport& after = second.m_bound.value().m_binding;
			check(before.m_strategy == after.m_strategy && before.m_tool == after.m_tool && before.m_tcp == after.m_tcp);
			for (const auto& [role, handle] : before.m_roles)
			{
				const InstanceKey& key = after.m_roles.at(role).m_key;
				check(handle.m_key.m_provider_id == key.m_provider_id && handle.m_key.m_export_id == key.m_export_id);
			}
			break;
		}
		default:
			check(false);
		}
	}
}

int main(int argc, char** argv)
{
	try
	{
		int n{};
		check(2 == argc && utility::to_number(argv[1], n));
		test(n);
		return 0;
	}
	catch (const Error& err)
	{
		std::cerr << err.m_code << " " << err.m_path << " " << err.m_message << "\n";
	}
	catch (const std::exception& err)
	{
		std::cerr << err.what() << "\n";
	}
	return 1;
}

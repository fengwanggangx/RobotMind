#include <iostream>
#include <limits>
#include <random>
#include <robotmind/capability/runtime.h>
#include <stdexcept>
using namespace robotmind;

namespace robotmind
{
	// Inject an inconsistent candidate after assembly without a production mutation API.
	struct RegistryTestAccess
	{
		static UpdateReceipt commit(CapabilityRegistry& registry, const AssessmentContext& ctx, const AssemblyReport& report)
		{
			return registry.synchronize(ctx, &report, "");
		}
	};
}

#include "ResolutionFixture.h"

namespace
{
	void basic()
	{
		Fixture idle("d", false);
		check("BODY_NOT_ACTIVE" == idle.view()->list().error().m_code, "R02 empty");
		for (const auto& [name, count] : std::map<std::string, size_t>{ { "a", 6 }, { "b", 6 }, { "c", 8 }, { "d", 2 }, { "custom", 0 } })
		{
			Fixture f(name);
			check(count == f.view()->entries().size() && f.view()->verify(), "R01 " + name);
			if ("d" == name)
			{
				check("NO_CAPABILITY" == f.view()->find({ "jaw.close" }).error().m_code, "R07 no operation");
			}
		}
		Fixture f;
		_TySnapshot old = f.view();
		const DependencyIndex& index = old->index();
		check(7 == index.edgeCount(SourceKind::Device) && 8 == index.edgeCount(SourceKind::Provider) && 1 == index.edgeCount(SourceKind::Service), "R09 edges");
		check(2 == old->dependents(old->scope(), SourceKey::device(DeviceId{ "gripper_main" })).value().size(), "R10 jaw");
		InstanceHandle jaw = f.handle("jaw.close");
		RequestAssessment request = f.m_runtime.evaluateRequest(jaw, { "jaw.close" }, { { "target_opening_m", { 0.11 }, "m" } }, 0).value();
		check(!request.m_eligible && "OUT_OF_RANGE" == request.m_errors.at(0).m_code && old == f.view(), "R08 no mutation");
		check(2 == f.health("arm_main", Health::Fault, 1).m_evaluated && Availability::Available == f.status("jaw.close"), "R14 physical parent");
		check(Availability::Available == old->get(f.handle("arm.move")).value().m_assessment.m_status && Availability::Unavailable == f.status("arm.move") && old->verify() && f.view()->verify(), "R45 immutable");
		f.activity(Activity::Busy, 2);
		QueryResult result = f.view()->find({ "jaw.close" }, true).value();
		check(1 == result.m_matched_count && result.m_items.empty(), "R06 filtered");
		check(2 == f.activity(Activity::Stopping, 3).m_evaluated && Availability::Busy == f.status("jaw.close") && 2 == f.activity(Activity::Idle, 4).m_evaluated && Availability::Available == f.status("jaw.close"), "R16 busy stopping idle");
		DependencyIndex copy = f.view()->index();
		copy.detach(jaw.m_key);
		check(!copy.verify(f.view()->entries()) && copy.attach(old->entries().at(jaw.m_key).m_instance).ok() && copy.verify(f.view()->entries()) && 1 == f.m_runtime.recover(4).value().m_rebuilt, "R15 rebuild");
	}

	void injected()
	{
		Fixture f;
		CapabilityAssembler assembler(f.m_manager);
		AssemblyReport report = assembler.assemble(f.m_input, f.m_plan);
		CapabilityRegistry registry;
		AssessmentContext ctx = assembler.context(f.m_input.m_services, 0);
		report.m_instances.push_back(report.m_instances.front());
		UpdateReceipt duplicate = RegistryTestAccess::commit(registry, ctx, report);
		check(RegistryMode::Invalid == duplicate.m_mode && "REGISTRY_DUPLICATE_INSTANCE" == duplicate.m_diagnostics.front().m_code && registry.snapshot()->entries().empty(), "R03 duplicate");
		report.m_instances.pop_back();
		require(RegistryMode::Ready == RegistryTestAccess::commit(registry, ctx, report).m_mode, "retry");
		ProviderPlan other = f.load("b");
		require(f.m_manager.switchBody(other.m_body_id).ok(), "switch");
		AssemblyReport newReport = assembler.assemble(f.m_input, other);
		newReport.m_instances.push_back(report.m_instances.front());
		UpdateReceipt mixed = RegistryTestAccess::commit(registry, assembler.context(f.m_input.m_services, 1), newReport);
		check(RegistryMode::Invalid == mixed.m_mode && "REGISTRY_SCOPE_MISMATCH" == mixed.m_diagnostics.front().m_code, "R04 stale report");
		check(registry.snapshot()->entries().empty() && !registry.snapshot()->list().ok(), "R36 committed source invalid candidate");
	}

	void multi()
	{
		Fixture f("c", false);
		ProviderBinding extra = f.m_plan.m_bindings.front();
		extra.m_id = "second";
		extra.m_type = "sim.other";
		ProviderDescriptor desc = f.m_input.m_types.at("sim.rgbd");
		desc.m_type = extra.m_type;
		DefinitionSpec def = f.m_input.m_definitions.front().getSemantics();
		def.m_key.m_minor = 1;
		f.m_input.m_definitions.emplace_back(def);
		desc.m_exports.front().m_definition = def.m_key;
		f.m_input.m_types.emplace(desc.m_type, desc);
		f.m_plan.m_bindings.push_back(extra);
		f.activate();
		QueryResult both = f.view()->find({ "camera.capture" }).value();
		check(2 == both.m_items.size() && "camera_provider" == both.m_items.front().m_key.m_provider_id && 1 == f.view()->find({ "camera.capture", 1, 1 }).value().m_matched_count, "R05 two versions");
		check(2 == f.health("camera_front", Health::Fault, 1).m_evaluated && f.m_runtime.withdrawProvider(f.ref("second"), 2).value().m_published && 1 == f.view()->find({ "camera.capture" }).value().m_matched_count, "R13 shared device");
		Fixture g("c", false);
		ProviderDescriptor& camera = g.m_input.m_types.at("sim.rgbd");
		camera.m_devices.at("camera").m_allow_shared = true;
		camera.m_devices["right"] = { { "camera.rgbd", "arm.serial" }, true, {} };
		camera.m_exports.front().m_roles.insert("right");
		camera.m_exports.front().m_resources["right"] = Access::Read;
		DeviceId& right = g.m_plan.m_bindings.front().m_devices["right"];
		right = DeviceId{ "camera_front" };
		g.activate();
		_TyDependencies dependencies = g.view()->dependencies(g.handle("camera.capture")).value();
		check(2 == dependencies.at(SourceKey::device(right)).size() && 1 == g.health("camera_front", Health::Warning, 1).m_evaluated, "R11 shared roles");
		right = DeviceId{ "arm_main" };
		require(g.m_runtime.reload(g.m_input, g.m_plan, 2).value().m_published, "fusion");
		require(g.m_manager.applyStateUpdate(g.event("camera_front", 3)).ok(), "camera updated");
		check(3 == g.health("arm_main", Health::Fault, 3).m_evaluated && Availability::Unavailable == g.status("camera.capture"), "R12 fusion dedup");
	}

	void updates()
	{
		Fixture f("a");
		StateUpdate ev = f.event("camera_front", 1);
		ev.m_lifecycle = DeviceLifecycle::Offline;
		check(1 == f.m_runtime.applyDeviceUpdate(ev, 1).value().m_evaluated && Availability::Available == f.status("scene.observe"), "R17 camera");
		RegistryScope scope = f.view()->scope();
		ServiceSnapshot svc{ { "vision.infer" }, {}, 2, 2 };
		auto service = [&]()
		{
			return f.m_runtime.submitServiceState(scope, "sim_vision", svc, svc.m_sample_time).value();
		};
		require(1 == service().m_evaluated && Availability::Unknown == f.status("scene.observe"), "unknown");
		svc.m_online = false;
		++svc.m_revision;
		require(1 == service().m_evaluated && Availability::Unavailable == f.status("scene.observe"), "offline");
		svc.m_online = true;
		++svc.m_revision;
		check(1 == service().m_evaluated && Availability::Available == f.status("scene.observe"), "R18 service");
		++svc.m_revision;
		svc.m_contract.m_minor = 1;
		check(1 == service().m_evaluated && Availability::Stale == f.status("scene.observe"), "R19 contract");
		svc.m_online = false;
		check(RegistryMode::Invalid == service().m_mode && !f.view()->list().ok(), "R24 conflict");
		Fixture g;
		g.m_control->m_phase = ProviderPhase::Fault;
		g.m_control->m_revision = 2;
		check(2 == g.health("gripper_main", Health::Fault, 3).m_evaluated && 2 == g.view()->get(g.handle("jaw.close")).value().m_assessment.m_reasons.size(), "R20 two sources");
		size_t delivered = 0;
		g.m_runtime.subscribe({}, [&](const ChangeBatch&)
		{
			++delivered;
		});
		StateUpdate telemetry = g.event("gripper_main", 4);
		telemetry.m_telemetry = PropertySet({ { "temperature_c", { 32.0 } } });
		check(2 == g.m_runtime.applyDeviceUpdate(telemetry, 4).value().m_evaluated && 1 == g.view()->structureRevision() && 0 == delivered, "R21 telemetry");
		uint64_t revision = g.view()->revision();
		check(!g.m_runtime.applyDeviceUpdate(telemetry, 4).ok() && revision == g.view()->revision(), "R22 duplicate");
		require(g.m_manager.applyStateUpdate(g.event("arm_main", 5)).ok(), "out of band");
		check(2 == g.m_runtime.tick(5).value().m_evaluated, "R23 reconciliation");
		g.m_control->m_phase = ProviderPhase::Ready;
		UpdateReceipt conflict = g.health("arm_main", Health::Fault, 6);
		check(conflict.m_source_accepted && RegistryMode::Invalid == conflict.m_mode && !g.view()->list().ok(), "R44 incompatible source");
	}

	void clockTests()
	{
		Fixture f;
		check(!f.m_runtime.tick(40).value().m_published, "R25 no ttl");
		require(8 == f.m_runtime.setMaxAge(100, 40).value().m_evaluated, "ttl");
		f.health("gripper_main", Health::Healthy, 40);
		require(!f.m_runtime.tick(99).value().m_published, "before deadline");
		check(8 == f.m_runtime.tick(100).value().m_evaluated && Availability::Unknown == f.status("jaw.close"), "R26 boundary");
		check(140 == f.view()->get(f.handle("jaw.close")).value().m_next_check && 0 == f.m_runtime.tick(100).value().m_evaluated, "R27 future only");
		f.m_control->m_phase = ProviderPhase::Ready;
		f.m_control->m_revision = 2;
		f.m_control->m_sample = 120;
		require(2 == f.m_runtime.tick(120).value().m_evaluated && Availability::Available == f.status("jaw.close"), "fresh self test");
		f.health("gripper_main", Health::Healthy, 139);
		check(0 == f.m_runtime.tick(140).value().m_evaluated && 220 == f.view()->get(f.handle("jaw.open")).value().m_next_check, "R28 cancelled");
		check(2 == f.m_runtime.tick(400).value().m_evaluated && !f.m_runtime.tick(401).value().m_published, "R29 jump");
		check(!f.m_runtime.setMaxAge(0, 401).ok() && 8 == f.m_runtime.setMaxAge({}, 401).value().m_evaluated, "R31 disabled");
		f.m_control->m_sample = 500;
		f.m_control->m_revision = 3;
		require(2 == f.m_runtime.tick(450).value().m_evaluated && Availability::Unknown == f.status("jaw.close"), "future sample");
		require(!f.m_runtime.tick(449).ok() && 2 == f.m_runtime.tick(500).value().m_evaluated, "regression");
		RegistryEntry entry = f.view()->get(f.handle("jaw.close")).value();
		ExpirySchedule schedule;
		entry.m_evidence.clear();
		entry.m_evidence[SourceKey::device(DeviceId{ "none" })] = { 1, {}, 0 };
		entry.m_evidence[SourceKey::provider("last", 1)] = { 1, std::numeric_limits<uint64_t>::max() - 1, 0 };
		schedule.schedule(entry, std::numeric_limits<uint64_t>::max(), 10);
		check(!entry.m_next_check.has_value(), "R30 no wrap");
	}

	void replacement()
	{
		Fixture f;
		ProviderRef ref = f.ref();
		ProviderPlan single = f.single();
		InstanceHandle old = f.handle("jaw.open"), arm = f.handle("arm.move");
		UpdateReceipt update = f.m_runtime.replaceProvider(ref, f.m_input, single, 1).value();
		check(2 == update.m_evaluated && !f.view()->get(old).ok() && f.view()->get(arm).ok() && 8 == f.view()->entries().size(), "R32 selective replace");
		check("PROVIDER_STALE_GENERATION" == f.m_runtime.withdrawProvider(ref, 1).error().m_code, "R34 late retirement");
		single.m_bindings.front().m_exports = { "open" };
		require(1 == f.m_runtime.replaceProvider(f.ref(), f.m_input, single, 2).value().m_evaluated && 7 == f.view()->entries().size(), "one export");
		single.m_bindings.front().m_exports.clear();
		check(0 == f.m_runtime.replaceProvider(f.ref(), f.m_input, single, 3).value().m_evaluated && 6 == f.view()->entries().size() && f.view()->verify(), "R33 zero exports");
		_TySnapshot last = f.view();
		f.m_control->m_fail = true;
		check(!f.m_runtime.replaceProvider(f.ref(), f.m_input, f.single(), 4).ok() && last == f.view(), "R35 rollback");
		f.m_control->m_fail = false;
		require(f.m_runtime.withdrawProvider(f.ref(), 5).value().m_published && !container::with(f.view()->providers(), std::string("jaw_provider")), "withdraw");
		Fixture g("a");
		ProviderPlan b = g.load("b");
		InstanceHandle initial = g.handle("jaw.close");
		g.activity(Activity::Busy, 1);
		check(!g.m_runtime.activateAndAssemble(g.m_input, b, 2).ok() && g.view()->get(initial).ok(), "R37 busy switch");
		g.activity(Activity::Idle, 3);
		require(RegistryMode::Ready == g.m_runtime.activateAndAssemble(g.m_input, b, 4).value().m_mode, "switch B");
		require(RegistryMode::Ready == g.m_runtime.activateAndAssemble(g.m_input, g.m_plan, 5).value().m_mode, "switch A");
		check(!g.view()->get(initial).ok() && initial != g.handle("jaw.close"), "R38 epochs");
		require(g.m_runtime.activateAndAssemble(g.m_input, b, 6).ok(), "switch B again");
		g.m_control->m_fail = true;
		check(RegistryMode::Pending == g.m_runtime.activateAndAssemble(g.m_input, g.m_plan, 7).value().m_mode && g.view()->entries().empty(), "R39 pending");
		g.m_control->m_fail = false;
		require(RegistryMode::Ready == g.m_runtime.recover(8).value().m_mode, "recover pending");
		StateUpdate late = g.event("camera_front", 11);
		require(g.m_runtime.setMaxAge(10, 8).ok(), "ttl before deactivate");
		require(g.m_runtime.deactivate(9).ok(), "deactivate");
		check(!g.m_runtime.applyDeviceUpdate(late, 11).ok() && 0 == g.m_runtime.tick(25).value().m_evaluated && RegistryMode::Empty == g.view()->mode(), "R40 clear");
	}

	void notifications()
	{
		Fixture f;
		std::vector<ChangeKind> changes;
		ChangeFilter filter;
		filter.m_operation = "jaw.close";
		Subscription token = f.m_runtime.subscribe(filter, [&changes](const ChangeBatch& batch)
		{
			changes.push_back(batch.m_changes.front().m_kind);
		});
		f.health("gripper_main", Health::Fault, 1);
		f.m_control->m_phase = ProviderPhase::Fault;
		f.m_control->m_revision = 2;
		require(f.m_runtime.tick(2).ok(), "provider fault");
		check(std::vector<ChangeKind>{ ChangeKind::AvailabilityChanged, ChangeKind::ReasonsChanged } == changes, "R41 reasons");
		f.m_runtime.unsubscribe(token.m_token);
		Fixture g;
		std::vector<uint64_t> seen;
		bool queued = false, resync = false;
		g.m_runtime.subscribe(filter, [&](const ChangeBatch& batch)
		{
			if (1 == batch.m_delivery_sequence)
			{
				StateUpdate ev = g.event("gripper_main", 2);
				ev.m_health = Health::Healthy;
				queued = g.m_runtime.applyDeviceUpdate(ev, 2).value().m_deferred;
				throw std::runtime_error("bad observer");
			}
			resync = ChangeKind::ResyncRequired == batch.m_changes.front().m_kind;
		});
		g.m_runtime.subscribe(filter, [&](const ChangeBatch& batch)
		{
			if (batch.m_after == g.view())
			{
				seen.push_back(batch.m_delivery_sequence);
			}
		});
		UpdateReceipt fault = g.health("gripper_main", Health::Fault, 1);
		check(queued && 1 == seen.size() && !fault.m_diagnostics.empty() && Availability::Unavailable == g.status("jaw.close"), "R42 deferred");
		require(g.m_runtime.tick(2).ok() && Availability::Available == g.status("jaw.close") && resync, "delivery gap");
		g.health("camera_front", Health::Fault, 3);
		g.health("gripper_main", Health::Fault, 4);
		check(std::vector<uint64_t>{ 1, 2, 3 } == seen && !resync, "R43 filtered sequence");
		require(g.m_runtime.close(5).ok() && !g.m_runtime.tick(6).ok(), "closed");
	}

	void replay()
	{
		Fixture f;
		std::mt19937 random(37291);
		std::vector<std::string> ids{ "arm_main", "gripper_main", "vacuum_main", "camera_front" };
		require(f.m_runtime.setMaxAge(30, 0).ok(), "ttl replay");
		uint64_t revision = 1;
		for (uint64_t now = 1; now <= 200; ++now)
		{
			switch (random() % 6)
			{
			case 0:
				require(f.m_runtime.replaceProvider(f.ref(), f.m_input, f.single(), now).ok(), "random replacement");
				break;
			case 1:
				require(f.m_runtime.submitServiceState(f.view()->scope(), "sim_vision", ServiceSnapshot{ { "vision.infer" }, 0 != random() % 2, ++revision, now }, now).ok(), "random service");
				break;
			case 2:
				require(f.m_runtime.tick(now).ok(), "random time");
				break;
			case 3:
				require(f.m_runtime.setMaxAge(0 == random() % 2 ? std::optional<uint64_t>(15) : std::nullopt, now).ok(), "random policy");
				break;
			default:
				f.health(ids[random() % ids.size()], static_cast<Health>(random() % 5), now);
				break;
			}
			_TySnapshot view = f.view();
			AssessmentContext ctx = f.m_runtime.context();
			require(view->verify() && 8 == view->entries().size(), "replay membership " + std::to_string(now));
			for (const auto& [key, entry] : view->entries())
			{
				Assessment expected = entry.m_instance.assess(ctx).value();
				const Assessment& cached = entry.m_assessment;
				require(expected.m_status == cached.m_status && expected.m_reasons == cached.m_reasons && expected.m_versions == cached.m_versions && expected.m_valid_until == cached.m_valid_until, "replay " + std::to_string(now) + " " + key.m_provider_id);
			}
		}
		check(true, "R46 200 deterministic rounds");
	}
}

int main(int argc, char** argv)
{
	if (3 != argc)
	{
		return 2;
	}
	directory = argv[1];
	config = argv[2];
	try
	{
		basic();
		injected();
		multi();
		updates();
		clockTests();
		replacement();
		notifications();
		replay();
	}
	catch (const std::exception& err)
	{
		std::cerr << "FAIL " << err.what() << "\n";
		return 1;
	}
	return 0;
}

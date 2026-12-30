#include <iostream>
#include <robotmind/capability/runtime.h>
#include <robotmind/common/numeric.h>
using namespace robotmind;

namespace
{
	int fail(const Error& err)
	{
		std::cerr << err.m_code << " " << err.m_message << " " << err.m_path << " " << err.m_related_id << " " << err.m_details << "\n";
		return 1;
	}

	Result<ResolutionDecision> inspect(CapabilityRuntime& runtime, double mass, uint64_t now)
	{
		ResolutionRequest req;
		req.m_request_id = "jaw-demo";
		req.m_requirement.m_minimum = { "jaw.close" };
		req.m_requirement.m_args = { { "target_opening_m", { 0.06 }, "m" } };
		req.m_requirement.m_limits = { { "rated_payload_kg", LimitKind::Interval, mass, "kg" } };
		Result<ResolutionDecision> decision = runtime.resolve(req, now);
		if (!decision.ok())
		{
			return decision.error();
		}
		const ResolutionReport& report = decision.value().m_report;
		std::cout << "RESOLVE revision=" << report.m_stamp.m_revision << " kg=" << mass << " " << toString(report.m_status) << "\n";
		for (const auto& item : report.m_candidates)
		{
			std::cout << "  " << item.m_handle.m_key.m_provider_id << " " << toString(item.m_assessment.m_availability.m_status);
			if (item.m_rank.has_value())
			{
				std::cout << " rank=" << item.m_position << " cost=" << item.m_rank->m_cost << " by=" << item.m_deciding_field;
			}
			for (const auto& issue : item.m_issues)
			{
				std::cout << " " << issue.m_error.m_code;
			}
			std::cout << "\n";
		}
		return decision;
	}
}

int main(int argc, char** argv)
{
	double width = 0;
	bool resolver = 4 == argc && "--demo-resolver" == std::string_view(argv[3]);
	bool demo = resolver || (4 == argc && "--demo-fault" == std::string_view(argv[3]));
	if ((!demo && 3 != argc && 5 != argc) || (5 == argc && ("--jaw-close-m" != std::string_view(argv[3]) || !utility::to_number(argv[4], width))))
	{
		std::cerr << "Usage: CapabilityInspector <body.json> <providers.json> [--jaw-close-m width | --demo-fault | --demo-resolver]\n";
		return 2;
	}
	BodyManager manager;
	Result<BodyId> id = manager.loadBody(argv[1]);
	if (!id.ok())
	{
		return fail(id.error());
	}
	Result<ProviderPlan> plan = loadProviderPlan(argv[2], id.value());
	if (!plan.ok())
	{
		return fail(plan.error());
	}
	CapabilityRuntime runtime(manager);
	Result<UpdateReceipt> loaded = runtime.activateAndAssemble(simulationInput(), plan.value(), 0);
	if (!loaded.ok())
	{
		return fail(loaded.error());
	}
	_TySnapshot view = runtime.snapshot();
	if (RegistryMode::Ready != view->mode())
	{
		return fail(*view->diagnostic());
	}
	QueryResult all = view->list().value();
	std::cout << "SIMULATION " << id.value().m_value << " epoch=" << view->scope().m_epoch << " providers=" << view->providers().size() << " instances=" << all.m_matched_count << "\n";
	bool matched = false, eligible = false;
	for (const auto& handle : all.m_items)
	{
		const RegistryEntry& entry = view->entries().at(handle.m_key);
		const CapabilityInstance& instance = entry.m_instance;
		const DefinitionKey& def = instance.getDefinitionKey();
		std::cout << def.m_name << "@" << def.m_major << "." << def.m_minor << " " << instance.getProviderRef() << "#" << instance.getKey().m_generation << " " << toString(entry.m_assessment.m_status) << "\n";
		for (const auto& [role, device] : instance.getDeviceRefs())
		{
			std::cout << "  " << role << " -> " << device.m_ref.m_device_id.m_value << " (" << device.m_node.m_value << ")\n";
		}
		for (const auto& [role, service] : instance.getServiceRefs())
		{
			std::cout << "  " << role << " -> " << service.first << "\n";
		}
		for (const auto& [key, mode] : instance.getResourceClaims())
		{
			std::cout << "  " << key << (Access::Read == mode ? " read" : " exclusive") << "\n";
		}
		for (const auto& [key, limit] : instance.getLimits())
		{
			std::cout << "  " << key << " " << (limit.m_known ? "" : "UNKNOWN ") << limit.m_range.m_unit;
			if (limit.m_range.m_min.has_value())
			{
				std::cout << " min=" << *limit.m_range.m_min;
			}
			if (limit.m_range.m_max.has_value())
			{
				std::cout << " max=" << *limit.m_range.m_max;
			}
			for (const auto& source : limit.m_sources)
			{
				std::cout << " from " << source.m_source << "." << source.m_path;
			}
			std::cout << "\n";
		}
		for (const auto& reason : entry.m_assessment.m_reasons)
		{
			std::cout << "  " << reason.m_code << " " << reason.m_id << "\n";
		}
		if (5 == argc && "jaw.close" == def.m_name)
		{
			matched = true;
			Result<RequestAssessment> req = runtime.evaluateRequest(handle, { "jaw.close" }, { { "target_opening_m", { width }, "m" } }, 0);
			if (!req.ok())
			{
				return fail(req.error());
			}
			eligible = eligible || req.value().m_eligible;
			std::cout << "  REQUEST " << (req.value().m_eligible ? "ELIGIBLE" : "REJECTED") << " (no command sent)\n";
			for (const auto& err : req.value().m_errors)
			{
				fail(err);
			}
		}
	}
	if (demo)
	{
		DeviceId jaw{ "gripper_main" };
		std::vector<InstanceHandle> keys = view->dependents(view->scope(), SourceKey::device(jaw)).value();
		if (keys.empty())
		{
			return fail(Error("NO_CAPABILITY", "Demo requires gripper_main"));
		}
		std::cout << "gripper_main ->";
		for (const auto& key : keys)
		{
			std::cout << " " << view->entries().at(key.m_key).m_instance.getDefinitionKey().m_name;
		}
		std::cout << "\n";
		std::optional<BindingProposal> original;
		if (resolver)
		{
			Result<ResolutionDecision> first = inspect(runtime, 0.8, 0);
			Result<ResolutionDecision> excess = inspect(runtime, 1.3, 0);
			if (!first.ok())
			{
				return fail(first.error());
			}
			if (!excess.ok())
			{
				return fail(excess.error());
			}
			original = std::move(first).value().m_proposal;
			if (!original.has_value() || excess.value().m_proposal.has_value())
			{
				return 1;
			}
		}
		StateUpdate ev;
		ev.m_ref = { id.value(), view->scope().m_epoch, jaw };
		ev.m_source = "simulator";
		for (Health health : { Health::Fault, Health::Healthy })
		{
			ev.m_health = health;
			ev.m_sample_time = ++ev.m_seq;
			Result<UpdateReceipt> update = runtime.applyDeviceUpdate(ev, ev.m_sample_time);
			if (!update.ok())
			{
				return fail(update.error());
			}
			_TySnapshot current = runtime.snapshot();
			if (RegistryMode::Ready != current->mode())
			{
				return 1;
			}
			if (resolver)
			{
				Result<ResolutionDecision> decision = inspect(runtime, 0.8, ev.m_sample_time);
				if (!decision.ok())
				{
					return fail(decision.error());
				}
				if ((Health::Healthy == health) != decision.value().m_proposal.has_value())
				{
					return 1;
				}
				if (Health::Fault == health)
				{
					Result<RevalidationReport> review = runtime.revalidate(*original, ev.m_sample_time);
					if (!review.ok() || review.value().valid())
					{
						return 1;
					}
					std::cout << "ORIGINAL INVALIDATED\n";
				}
			}
			std::cout << (Health::Fault == health ? "FAULT" : "RECOVERY") << " revision=" << current->revision() << " evaluated=" << update.value().m_evaluated << " available=" << current->list(true).value().m_items.size() << "/" << current->entries().size() << "\n";
		}
	}
	if (5 == argc && !matched)
	{
		return fail(Error("NO_CAPABILITY", "No jaw.close instance"));
	}
	return 5 == argc && !eligible ? 1 : 0;
}

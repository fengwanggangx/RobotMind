#include "ResolutionFixture.h"
#include <limits>
#include <random>
using namespace robotmind;

namespace robotmind
{
	struct ResolverTestAccess
	{
		static void corrupt(ResolutionFrame& frame)
		{
			++frame.m_context.m_providers.at("jaw_provider").m_revision;
		}
	};
}

namespace
{
	ResolutionRequest jaw(double kg = 0.8, double opening = 0.06)
	{
		ResolutionRequest req;
		req.m_request_id = "jaw";
		req.m_requirement.m_minimum = { "jaw.close" };
		req.m_requirement.m_args = { { "target_opening_m", { opening }, "m" } };
		req.m_requirement.m_limits = { { "rated_payload_kg", LimitKind::Interval, kg, "kg" } };
		return req;
	}

	ResolutionRequest camera()
	{
		ResolutionRequest req;
		req.m_request_id = "capture";
		req.m_requirement.m_minimum = { "camera.capture" };
		req.m_requirement.m_args = { { "format", { std::string("rgbd") }, "" } };
		return req;
	}

	ResolutionRequest observe(const RegistryScope& scope, int64_t sample)
	{
		ResolutionRequest req;
		req.m_request_id = "observe";
		req.m_requirement.m_minimum = { "scene.observe" };
		_TyValues frame{ { "frame_id", { std::string("front") } }, { "calibration_revision", { std::string("cal") } }, { "source", { std::string("camera") } }, { "body_id", { scope.m_body_id.m_value } }, { "format", { std::string("rgbd") } }, { "epoch", { static_cast<int64_t>(scope.m_epoch) } }, { "sample_time_ms", { sample } } };
		req.m_requirement.m_args = { { "frame", { frame }, "" }, { "object_id", { std::string("water") }, "" }, { "predicates", { PropertyValue::_TyArray{ { std::string("visible") } } }, "" } };
		return req;
	}

	ResolutionReport probe(Fixture& f, const ResolutionRequest& req, uint64_t now = 0)
	{
		Result<ResolutionReport> result = f.m_runtime.probe(req, now);
		if (!result.ok())
		{
			throw std::runtime_error(result.error().m_code + " " + result.error().m_message);
		}
		return std::move(result).value();
	}

	BindingProposal choose(Fixture& f, const ResolutionRequest& req, uint64_t now = 0)
	{
		Result<ResolutionDecision> result = f.m_runtime.resolve(req, now);
		require(result.ok(), "resolve failed");
		require(result.value().m_proposal.has_value(), toString(result.value().m_report.m_status));
		return std::move(result).value().m_proposal.value();
	}

	void dual(Fixture& f, bool reverse = false, bool newer = false)
	{
		ProviderBinding extra = f.m_plan.m_bindings.front();
		extra.m_id = "second";
		extra.m_type = "sim.second";
		ProviderDescriptor desc = f.m_input.m_types.at("sim.rgbd");
		desc.m_type = extra.m_type;
		if (newer)
		{
			DefinitionSpec def = f.m_input.m_definitions.front().getSemantics();
			def.m_key.m_minor = 1;
			def.m_inputs.front().m_required = false;
			def.m_inputs.front().m_default = PropertyValue{ std::string("rgbd") };
			f.m_input.m_definitions.emplace_back(def);
			desc.m_exports.front().m_definition = def.m_key;
		}
		f.m_input.m_types.emplace(desc.m_type, desc);
		f.m_plan.m_bindings.push_back(extra);
		if (reverse)
		{
			std::reverse(f.m_plan.m_bindings.begin(), f.m_plan.m_bindings.end());
		}
		f.activate();
	}

	bool has(const ResolutionReport& report, const std::string& code)
	{
		return container::with(report.m_reason_counts, code);
	}

	void requests()
	{
		Fixture empty("custom");
		check(ResolutionStatus::NoCapability == probe(empty, jaw()).m_status, "S01 empty");
		Fixture f;
		ResolutionRequest req = jaw();
		req.m_requirement.m_minimum.m_minor = 2;
		ResolutionReport mismatch = probe(f, req);
		check(ResolutionStatus::VersionMismatch == mismatch.m_status && 1 == mismatch.m_versions.size(), "S02 version");
		Fixture multi("c", false);
		dual(multi, false, true);
		ResolutionReport both = probe(multi, camera());
		check(2 == both.m_order.size() && "camera_provider" == both.m_selected->m_key.m_provider_id && 1 == both.m_candidates.back().m_definition.m_minor, "S03 minor");
		req = camera();
		req.m_requirement.m_args.clear();
		BindingProposal selected = choose(multi, req);
		check("rgbd" == std::get<std::string>(selected.inputs().at("format").m_value), "S07 defaults");
		check(1 == probe(multi, req).m_order.size() && "second" == selected.handle().m_key.m_provider_id, "S08 per candidate");
		req = jaw();
		req.m_requirement.m_args.push_back(req.m_requirement.m_args.front());
		require(!f.m_runtime.resolve(req, 0).ok(), "duplicate arg");
		req = jaw();
		req.m_requirement.m_limits.push_back(req.m_requirement.m_limits.front());
		check(!f.m_runtime.probe(req, 0).ok() && !f.m_runtime.probe(jaw(std::numeric_limits<double>::infinity()), 0).ok(), "S05 structural validation");
		req = jaw();
		req.m_requirement.m_args.front().m_unit = "mm";
		require(ResolutionStatus::NoEligible == probe(f, req).m_status, "wrong unit");
		req.m_requirement.m_args.clear();
		check(CheckResult::NotEvaluated == probe(f, req).m_candidates.front().m_checks.at("range"), "S06 missing input");
		check(probe(f, jaw(1.2, 0.02)).m_selected.has_value() && probe(f, jaw(1.2, 0.10)).m_selected.has_value() && has(probe(f, jaw(1.2, 0.11)), "OUT_OF_RANGE") && Range{ "m", 0.02, 0.1, false, false }.below(0.02) && Range{ "m", 0.02, 0.1, false, false }.above(0.1), "S09 endpoints");
		_TySnapshot before = f.view();
		check(choose(f, jaw()).handle() == f.handle("jaw.close") && has(probe(f, jaw(1.3)), "LIMIT_VIOLATION") && before == f.view(), "S10 payload");
		req = jaw();
		req.m_requirement.m_limits.front().m_unit = "g";
		require(has(probe(f, req), "LIMIT_UNIT_MISMATCH"), "demand unit");
		req.m_requirement.m_limits.front().m_key = "missing";
		check(has(probe(f, req), "LIMIT_UNSUPPORTED"), "S11 missing limit");
		req = jaw();
		req.m_requirement.m_traits.m_effects = { Effect::ReadOnly };
		require(has(probe(f, req), "TRAIT_MISMATCH"), "effect");
		req = jaw();
		req.m_requirement.m_traits.m_cancellation = { Cancellation::ConfirmedStop };
		require(has(probe(f, req), "TRAIT_MISMATCH"), "cancel");
		req = jaw();
		req.m_requirement.m_traits.m_require_repeatable = true;
		check(has(probe(f, req), "TRAIT_MISMATCH"), "S13 repeatable");
	}

	void states()
	{
		Fixture idle("c", false);
		require("BODY_NOT_ACTIVE" == idle.m_runtime.probe(jaw(), 0).error().m_code, "empty mode");
		idle.m_control->m_fail = true;
		require(RegistryMode::Pending == idle.m_runtime.activateAndAssemble(idle.m_input, idle.m_plan, 0).value().m_mode && "REGISTRY_PENDING" == idle.m_runtime.probe(jaw(), 0).error().m_code, "pending");
		require(idle.m_runtime.close(1).ok() && "REGISTRY_CLOSED" == idle.m_runtime.resolve(jaw(), 1).error().m_code, "closed");
		Fixture f;
		RegistryScope scope = f.view()->scope();
		ResolutionRequest req = observe(scope, 0);
		require(probe(f, req).m_selected.has_value(), "valid frame");
		++scope.m_epoch;
		check(has(probe(f, observe(scope, 0)), "BODY_STALE_EPOCH") && has(probe(f, observe(f.view()->scope(), 1)), "EVIDENCE_EXPIRED"), "S18 frame");
		ServiceSnapshot state{ { "vision.infer", 1, 1 }, true, 2, 1 };
		require(f.m_runtime.submitServiceState(f.view()->scope(), "sim_vision", state, 1).ok(), "change service");
		ResolutionReport stale = probe(f, req, 1);
		check(has(stale, "SERVICE_REPLACED") && CheckResult::NotEvaluated == stale.m_candidates.front().m_checks.at("input"), "S14 stale");
		state.m_online = false;
		require(f.m_runtime.submitServiceState(f.view()->scope(), "sim_vision", state, 1).ok(), "conflict");
		check("REGISTRY_INVALID" == f.m_runtime.probe(jaw(), 1).error().m_code, "S04 registry modes");
		Fixture g;
		g.activity(Activity::Busy, 1);
		ResolutionRequest busy = jaw();
		busy.m_options.m_required = g.handle("jaw.close");
		check(ResolutionStatus::WaitResource == probe(g, busy, 1).m_status, "S15 busy");
		ResolutionReport blocked = probe(g, jaw(1.3), 1);
		check(ResolutionStatus::NoEligible == blocked.m_status && has(blocked, "DEVICE_BUSY") && has(blocked, "LIMIT_VIOLATION"), "S16 busy overload");
		g.activity(Activity::Idle, 2);
		g.health("gripper_main", Health::Warning, 3);
		require(has(probe(g, jaw(), 3), "DEVICE_RESTRICTED"), "restricted");
		g.health("gripper_main", Health::Fault, 4);
		ResolutionReport fault = probe(g, jaw(), 4);
		check(has(fault, "DEVICE_FAULT") && !fault.m_candidates.front().m_rank.has_value(), "S19 unavailable");
		check(Availability::Available == g.status("vacuum.on") && 1 == fault.m_candidates.size() && !fault.m_selected.has_value(), "S20 operation isolation");
		require(g.m_runtime.setMaxAge(5, 4).ok(), "age");
		check(ResolutionStatus::NeedEvidence == probe(g, camera(), 5).m_status, "S17 expired");
	}

	void ranking()
	{
		Fixture plain("c", false), reverse("c", false);
		dual(plain);
		dual(reverse, true);
		ResolutionReport initial = probe(plain, camera());
		check(initial.m_order.size() == 2 && initial.m_order.front().m_key.m_provider_id == probe(reverse, camera()).m_order.front().m_key.m_provider_id && "instance_key" == initial.m_candidates.front().m_deciding_field, "S21 stable order");
		ExportCost low{ { { "camera.capture" }, "second", "capture" }, 3 };
		SelectionPolicy policy = SelectionPolicy::create("test", 1, 10, { low }).value();
		Fixture f("c", false, policy);
		dual(f);
		ResolutionRequest req = camera();
		ResolutionReport ordered = probe(f, req);
		InstanceHandle a = ordered.m_order.at(1), b = ordered.m_order.at(0);
		check("second" == b.m_key.m_provider_id && "cost" == ordered.m_candidates.back().m_deciding_field && ordered.m_candidates.back().m_rank->m_overridden, "S22 costs");
		req.m_options.m_preferred = a;
		require(a == choose(f, req).handle(), "preference priority");
		req.m_options.m_preferred = b;
		f.m_control->m_phase = ProviderPhase::Fault;
		f.m_control->m_revision = 2;
		BindingProposal fallback = choose(f, req, 1);
		check(a == fallback.handle(), "S23 preference fallback");
		f.m_control->m_phase = ProviderPhase::Ready;
		++f.m_control->m_revision;
		RevalidationReport review = f.m_runtime.revalidate(fallback, 2).value();
		check(review.valid() && a == review.m_proposal->handle() && b == choose(f, req, 2).handle(), "S35 never switch");
		req.m_options.m_required = b;
		require(!f.m_runtime.resolve(req, 2).ok(), "conflicting options");
		req.m_options.m_preferred.reset();
		req.m_options.m_required.reset();
		req.m_options.m_excluded = { a, b };
		check(ResolutionStatus::NoEligible == probe(f, req, 2).m_status, "S25 exclusion");
		req.m_options.m_excluded.clear();
		req.m_options.m_required = b;
		require(f.m_runtime.withdrawProvider(f.ref("second"), 3).ok(), "withdraw");
		check(ResolutionStatus::RequiredBindingLost == probe(f, req, 3).m_status, "S24 pinned revoked");
		check(!SelectionPolicy::create("cost", 1, -1, {}).ok() && !SelectionPolicy::create("cost", 1, 4294967296.0, {}).ok() && !SelectionPolicy::create("cost", 1, 1.5, {}).ok() && !SelectionPolicy::create("cost", 1, 0, { low, low }).ok(), "S26 invalid policy");
		Fixture extra("c", false);
		auto& exports = extra.m_input.m_types.at("sim.rgbd").m_exports;
		ExportSpec alt = exports.front();
		alt.m_id = "alternate";
		exports.push_back(alt);
		extra.m_plan.m_bindings.front().m_exports.push_back(alt.m_id);
		extra.activate();
		ResolutionReport available = probe(extra, camera());
		check(2 == available.m_order.size() && available.m_order.front().m_key.m_provider_id == available.m_order.back().m_key.m_provider_id, "S27 multiple exports");
		ResolutionFrame frame = extra.m_runtime.captureResolutionFrame(0).value();
		req = camera();
		req.m_options.m_required = available.m_order.back();
		check(2 == CapabilityResolver::probe(frame, camera(), {}).value().m_order.size() && available.m_order.back() == CapabilityResolver::probe(frame, req, {}).value().m_selected, "S37 retained alternatives");
	}

	void lifecycle()
	{
		Fixture f;
		size_t samples = f.m_control->m_samples;
		bool queued = false, denied = false;
		f.m_runtime.subscribe({}, [&](const ChangeBatch&)
		{
			if (!queued)
			{
				denied = "REGISTRY_REENTRANT_READ" == f.m_runtime.resolve(jaw(), 1).error().m_code;
				queued = f.m_runtime.applyDeviceUpdate(f.event("camera_front", 1), 1).value().m_deferred;
			}
		});
		f.m_control->m_phase = ProviderPhase::Fault;
		f.m_control->m_revision = 2;
		ResolutionFrame frame = f.m_runtime.captureResolutionFrame(1).value();
		check(queued && samples + 1 == f.m_control->m_samples && has(CapabilityResolver::probe(frame, jaw(), {}).value(), "PROVIDER_FAULT"), "S28 single capture");
		check(denied && "CLOCK_REGRESSION" == f.m_runtime.probe(jaw(), 0).error().m_code, "S29 reentrancy");
		ResolverTestAccess::corrupt(frame);
		check("RESOLUTION_INCONSISTENT" == CapabilityResolver::probe(frame, jaw(), {}).error().m_code, "S30 inconsistency");
		Fixture g;
		ResolutionRequest req = jaw();
		req.m_options.m_deadline = 5;
		BindingProposal timed = choose(g, req);
		require(!g.m_runtime.revalidate(timed, 5).value().valid() && ResolutionStatus::DeadlineExceeded == probe(g, req, 5).m_status, "deadline");
		Fixture timedInput("c", false);
		_TyProviderFactory factory = timedInput.m_input.m_factory;
		std::shared_ptr<Control> vision = std::make_shared<Control>();
		timedInput.m_input.m_factory = [factory, vision](const ProviderDescriptor& desc) -> std::unique_ptr<IProvider>
		{
			if ("sim.vision" == desc.m_type)
			{
				return std::make_unique<TestProvider>(factory(desc), vision);
			}
			return factory(desc);
		};
		timedInput.activate();
		vision->m_phase = ProviderPhase::Ready;
		vision->m_sample = 5;
		vision->m_revision = 2;
		RegistryScope scope = timedInput.view()->scope();
		require(timedInput.m_runtime.submitServiceState(scope, "sim_vision", { { "vision.infer" }, true, 2, 5 }, 5).ok() && timedInput.m_runtime.setMaxAge(10, 5).ok(), "fresh vision evidence");
		BindingProposal early = choose(timedInput, observe(scope, 0), 5);
		require(10 == early.validBefore() && 15 == early.entry().m_assessment.m_valid_until && !timedInput.m_runtime.revalidate(early, 10).value().valid(), "frame expires before provider");
		Fixture h;
		h.m_control->m_phase = ProviderPhase::Ready;
		h.m_control->m_revision = 2;
		h.m_control->m_sample = 5;
		h.health("gripper_main", Health::Healthy, 5);
		require(h.m_runtime.setMaxAge(10, 5).ok(), "ttl");
		BindingProposal limited = choose(h, jaw(), 5);
		check(15 == limited.validBefore() && !h.m_runtime.revalidate(limited, 15).value().valid(), "S31 validity");
		Fixture v;
		require(!choose(v, jaw()).validBefore().has_value(), "unbounded");
		v.m_control->m_phase = ProviderPhase::Ready;
		v.m_control->m_sample = 1;
		v.m_control->m_revision = 2;
		v.health("gripper_main", Health::Healthy, 1);
		require(v.m_runtime.setMaxAge(std::numeric_limits<uint64_t>::max(), 1).ok(), "overflow policy");
		check(!choose(v, jaw(), 1).validBefore().has_value(), "S32 no wrap");
		Fixture k;
		BindingProposal bound = choose(k, jaw());
		k.health("camera_front", Health::Fault, 1);
		check(k.m_runtime.revalidate(bound, 1).value().valid() && 1 == bound.stamp().m_revision, "S33 unrelated update");
		k.health("gripper_main", Health::Healthy, 2);
		RevalidationReport refreshed = k.m_runtime.revalidate(bound, 2).value();
		check(refreshed.valid() && refreshed.m_proposal->handle() == bound.handle() && refreshed.m_proposal->entry().m_evidence != bound.entry().m_evidence, "S34 refreshed evidence");
		require(k.m_runtime.replaceProvider(k.ref(), k.m_input, k.single(), 3).ok() && !k.m_runtime.revalidate(bound, 3).value().valid(), "replacement");
		ResolutionRequest pinned = jaw();
		pinned.m_options.m_required = bound.handle();
		require(ResolutionStatus::RequiredBindingLost == probe(k, pinned, 3).m_status, "pinned replacement");
		Fixture other;
		require(!other.m_runtime.revalidate(bound, 3).value().valid(), "cross runtime");
		BindingProposal next = choose(k, jaw(), 3);
		ProviderPlan d = k.load("d");
		require(k.m_runtime.activateAndAssemble(k.m_input, d, 4).ok(), "switch body");
		check(!k.m_runtime.revalidate(next, 4).value().valid(), "S36 scope");
		_TySnapshot before = k.view();
		for (int i = 0; i < 5; ++i)
		{
			require(probe(k, camera(), 4).m_selected.has_value(), "read only");
		}
		check(before == k.view(), "S38 no publication");
	}

	void discrete()
	{
		BodyManager manager;
		Body body = BodyLoader::loadFromString(R"json({
"schema_version":"1.0","body":{"id":"probe","name":"Probe","revision":"1","root_node":"base"},
"devices":[{"id":"probe","name":"Probe","type":"custom.probe","category":"other","required":true,"limits":{"modes":["a","b"],"allow_fast":true}}],
"nodes":[{"id":"base","kind":"device","device_id":"probe","name":"Probe"}],"mounts":[]})json")
		                .value();
		BodyId id = manager.registerBody(std::move(body)).value();

		CapabilityRuntime runtime(manager);
		AssemblyInput input = simulationInput();
		DefinitionSpec spec;
		spec.m_key = { "probe.read" };
		spec.m_completion = "Sample";
		spec.m_exclusions = "No physical action";
		spec.m_inputs = { { "mode", FieldType::String }, { "fast", FieldType::Boolean } };
		spec.m_limits = { { "modes", "", "mode", LimitKind::Choices }, { "allow_fast", "", "fast", LimitKind::Permission } };
		spec.m_resources["probe"] = Access::Read;
		input.m_definitions.emplace_back(spec);
		ProviderDescriptor& descriptor = input.m_types["sim.probe"];
		descriptor.m_type = "sim.probe";
		descriptor.m_version = "1";
		descriptor.m_devices["probe"].m_types.insert("custom.probe");
		ExportSpec& offer = descriptor.m_exports.emplace_back();
		offer.m_definition = spec.m_key;
		offer.m_id = "read";
		offer.m_roles.insert("probe");
		offer.m_resources = spec.m_resources;
		for (const auto& limit : spec.m_limits)
		{
			LimitSource& source = offer.m_limits[limit.m_key];
			source.m_role = "probe";
			source.m_value_field = limit.m_key;
		}
		ProviderPlan plan{ id, "1", {} };
		ProviderBinding& binding = plan.m_bindings.emplace_back();
		binding.m_id = "probe";
		binding.m_type = "sim.probe";
		binding.m_devices["probe"] = DeviceId{ "probe" };
		binding.m_exports = { "read" };

		binding.m_limits["modes"].m_choices = { "b", "c" };

		require(RegistryMode::Ready == runtime.activateAndAssemble(input, plan, 0).value().m_mode, "probe activation");
		ResolutionRequest req;
		req.m_request_id = "probe";
		req.m_requirement.m_minimum = spec.m_key;
		req.m_requirement.m_args = { { "mode", { std::string("b") }, "" }, { "fast", { false }, "" } };
		req.m_requirement.m_limits = { { "modes", LimitKind::Choices, std::string("b"), "" }, { "allow_fast", LimitKind::Permission, true, "" } };
		require(runtime.probe(req, 0).value().m_selected.has_value(), "permission allowed");
		req.m_requirement.m_limits.front().m_value = std::string("a");
		require(has(runtime.probe(req, 0).value(), "LIMIT_VIOLATION"), "choice refused");
		req.m_requirement.m_limits.front().m_value = std::string("b");
		binding.m_limits["allow_fast"].m_allowed = false;
		require(runtime.reload(input, plan, 1).ok() && has(runtime.probe(req, 1).value(), "LIMIT_VIOLATION"), "permission denied");
		offer.m_limits.at("allow_fast").m_value_field = "absent";
		binding.m_limits.erase("allow_fast");
		require(runtime.reload(input, plan, 2).ok(), "unknown reload");
		check(has(runtime.probe(req, 2).value(), "LIMIT_UNKNOWN"), "S12 discrete limits");
	}

	void replay()
	{
		std::mt19937 random(41004);
		for (int batch = 0; batch < 4; ++batch)
		{
			Fixture f("c", false);
			dual(f, 0 != batch % 2);
			for (uint64_t now = 1; now <= 50; ++now)
			{
				std::string trace = "seed=41004 batch=" + std::to_string(batch) + " round=" + std::to_string(now);
				if (0 == random() % 5)
				{
					ProviderPlan plan = f.m_plan;
					container::remove_at(plan.m_bindings, [](const ProviderBinding& v)
					{
						return "second" != v.m_id;
					});
					require(f.m_runtime.replaceProvider(f.ref("second"), f.m_input, plan, now).ok(), trace);
				}
				if (0 == random() % 3)
				{
					f.health("camera_front", 0 == random() % 2 ? Health::Fault : Health::Healthy, now);
				}
				ResolutionFrame frame = f.m_runtime.captureResolutionFrame(now).value();
				ResolutionRequest req = camera();
				if (0 == random() % 2)
				{
					req.m_options.m_preferred = f.handle("camera.capture");
				}
				if (0 == random() % 3)
				{
					InstanceHandle excluded = f.handle("camera.capture");
					if (req.m_options.m_preferred == excluded)
					{
						excluded = frame.snapshot()->find({ "camera.capture" }).value().m_items.back();
					}
					req.m_options.m_excluded.push_back(excluded);
				}
				double cost = static_cast<double>(random() % 3);
				SelectionPolicy policy = SelectionPolicy::create("random", 1, 1, { { { { "camera.capture" }, "second", "capture" }, cost } }).value();
				Result<ResolutionReport> result = CapabilityResolver::probe(frame, req, policy);
				if (!result.ok())
				{
					throw std::runtime_error(trace + " " + result.error().m_code);
				}
				ResolutionReport report = std::move(result).value();
				std::vector<InstanceHandle> expected;
				std::map<std::string, size_t> reasons;
				size_t count = 0;
				for (const auto& [key, entry] : frame.snapshot()->entries())
				{
					const DefinitionKey& def = entry.m_instance.getDefinitionKey();
					if ("camera.capture" != def.m_name || 1 != def.m_major)
					{
						continue;
					}
					InstanceHandle handle{ frame.snapshot()->scope(), key };
					require(report.m_candidates.at(count++).m_handle == handle, trace + " membership");
					RequestAssessment assessment = entry.m_instance.evaluateRequest(frame.context(), req.m_requirement.m_minimum, req.m_requirement.m_args).value();
					for (const auto& reason : assessment.m_availability.m_reasons)
					{
						++reasons[reason.m_code];
					}
					if (container::with(req.m_options.m_excluded, handle))
					{
						++reasons["EXCLUDED_HANDLE"];
						continue;
					}
					if (!assessment.m_eligible)
					{
						continue;
					}
					auto independent = [&](const InstanceHandle& item)
					{
						const std::string& id = item.m_key.m_provider_id;
						return std::tuple{ item != req.m_options.m_preferred, "second" == id ? cost : 1.0, id };
					};
					if (!expected.empty() && independent(handle) < independent(expected.front()))
					{
						expected.insert(expected.begin(), handle);
					}
					else
					{
						expected.push_back(handle);
					}
				}
				require(count == report.m_candidates.size() && report.m_order == expected && reasons == report.m_reason_counts && (expected.empty() ? !report.m_selected.has_value() : report.m_selected == expected.front()), trace + " cost=" + std::to_string(cost) + " revision=" + std::to_string(report.m_stamp.m_revision));
			}
		}
		check(true, "S39 independent replay 200 rounds");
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
		requests();
		discrete();
		states();
		ranking();
		lifecycle();
		replay();
	}
	catch (const std::exception& e)
	{
		std::cerr << "FAIL " << e.what() << "\n";
		return 1;
	}
	return 0;
}

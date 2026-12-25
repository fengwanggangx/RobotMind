#include <iostream>
#include <limits>
#include <robotmind/capability/assembler.h>
#include <stdexcept>
using namespace robotmind;

namespace
{
	void check(bool ok, const std::string& name)
	{
		if (!ok)
		{
			throw std::runtime_error(name);
		}
		std::cout << "PASS " << name << "\n";
	}

	bool contains(const ValidationReport& report, const std::string& code)
	{
		return std::ranges::any_of(report.m_errors, [&code](const Error& err)
		{
			return code == err.m_code;
		});
	}

	const CapabilityInstance& operation(const AssemblyReport& report, const std::string& name)
	{
		for (const auto& item : report.m_instances)
		{
			if (name == item.getDefinitionKey().m_name)
			{
				return item;
			}
		}
		throw std::runtime_error("Missing " + name);
	}

	struct Fixture
	{
		BodyManager m_manager;
		CapabilityAssembler m_assembler;
		AssemblyInput m_input;
		ProviderPlan m_plan;
		std::filesystem::path m_dir;

		Fixture(const std::filesystem::path& dir, const std::filesystem::path& file, const std::string& name = "a") : m_assembler(m_manager), m_input(simulationInput()), m_dir(dir)
		{
			BodyId id = m_manager.loadBody(dir / ("robot_" + name + ".json")).value();
			m_plan = loadProviderPlan(file, id).value();
			check(m_manager.activateBody(id).ok(), "activate " + name);
		}

		AssemblyReport build()
		{
			return m_assembler.assemble(m_input, m_plan);
		}

		AssessmentContext context(uint64_t now = 100)
		{
			return m_assembler.context(m_input.m_services, now);
		}

		ValidationReport validate()
		{
			return m_assembler.validatePlan(m_input, m_plan, m_manager.getActiveSnapshot().value());
		}

		void update(const std::string& id, uint64_t seq, Health health, Activity activity)
		{
			Body body = m_manager.getActiveSnapshot().value();
			StateUpdate ev;
			ev.m_ref = { body.getId(), body.getEpoch(), DeviceId{ id } };
			ev.m_source = "simulator";
			ev.m_sample_time = ev.m_seq = seq;
			ev.m_health = health;
			ev.m_activity = activity;
			if (!m_manager.applyStateUpdate(ev).ok())
			{
				throw std::runtime_error("Rejected update " + id);
			}
		}
	};

	void discrete()
	{
		BodyManager manager;
		Body body = BodyLoader::loadFromString(R"json({
"schema_version":"1.0","body":{"id":"probe","name":"Probe","revision":"1","root_node":"base"},
"devices":[{"id":"probe","name":"Probe","type":"custom.probe","category":"other","required":true,"limits":{"modes":["a","b"],"allow_fast":true}}],
"nodes":[{"id":"base","kind":"device","device_id":"probe","name":"Probe"}],"mounts":[]})json")
		                .value();
		BodyId id = manager.registerBody(std::move(body)).value();
		check(manager.activateBody(id).ok(), "custom test activation");
		CapabilityAssembler assembler(manager);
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
		binding.m_limits["allow_fast"].m_allowed = false;
		binding.m_limits["modes"].m_choices = { "b", "c" };
		AssemblyReport report = assembler.assemble(input, plan);
		const CapabilityInstance& probe = operation(report, "probe.read");
		auto test = [&](const std::string& mode, bool fast)
		{
			return probe.evaluateRequest(assembler.context({}, 0), spec.m_key, { { "mode", { mode }, "" }, { "fast", { fast }, "" } }).value().m_eligible;
		};
		check(test("b", false) && !test("a", false) && !test("c", false) && !test("b", true), "choice intersection and permission");
		binding.m_limits["modes"].m_choices = { "c" };
		check(contains(assembler.assemble(input, plan).m_validation, "LIMIT_EMPTY_INTERSECTION") && test("b", false), "empty choice rollback");
	}

	void contracts(Fixture& f)
	{
		std::vector<CapabilityDefinition>& defs = f.m_input.m_definitions;
		DefinitionSpec spec = defs.at(5).getSemantics();
		defs.emplace_back(spec);
		check(contains(f.validate(), "CAPABILITY_DUPLICATE_KEY"), "C01 duplicate");
		defs.pop_back();
		spec.m_key.m_minor = 1;
		defs.emplace_back(spec);
		AssemblyReport report = f.build();
		const CapabilityInstance& jaw = operation(report, "jaw.close");
		check(f.validate().valid() && 0 == jaw.getDefinitionKey().m_minor, "C02 exact minor");
		const CapabilityDefinition& def = jaw.getDefinition();
		check(!def.matches({ "jaw.close", 1, 1 }) && !def.matches({ "jaw.close", 2, 0 }) && defs.back().matches({ "jaw.close", 1, 0 }), "C03 version");
		defs.pop_back();
		spec.m_inputs.front().m_default = PropertyValue{ -1.0 };
		spec.m_inputs.push_back(spec.m_inputs.front());
		ParameterSpec optional = spec.m_inputs.front();
		optional.m_name = "optional";
		optional.m_required = false;
		spec.m_inputs.push_back(optional);
		check(3 == CapabilityDefinition(spec).validateDefinition().m_errors.size(), "C04 malformed fields");
		Argument width{ "target_opening_m", { 0.05 }, "m" };
		check(!def.validateInput({}).ok() && !def.validateInput({ width, width }).ok() && !def.validateInput({ width, { "bogus", { true }, "" } }).ok() && !def.validateInput({ { "target_opening_m", { std::numeric_limits<double>::infinity() }, "m" } }).ok() && !def.validateInput({ { "target_opening_m", { 0.05 }, "kg" } }).ok(), "C05 invalid input");
		check(def.validateOutput({ { "actual_opening_m", { 0.05 }, "m" }, { "contact", { false }, "" }, { "stop_reason", { std::string("TARGET") }, "" } }).ok(), "C06 valid empty grasp");
		check(!def.validateOutput({ { "status", { std::string("ACCEPTED") }, "" } }).ok(), "C07 no feedback");
		_TyValues pose{ { "frame_id", { std::string("base") } }, { "sample_time_ms", { int64_t{ 0 } } }, { "calibration_revision", { std::string("r1") } }, { "translation_m", { PropertyValue::_TyArray{ { 0.0 }, { 0.0 }, { 0.0 } } } }, { "rotation_xyzw", { PropertyValue::_TyArray{ { 0.0 }, { 0.0 }, { 0.0 }, { 0.0 } } } } };
		const CapabilityDefinition& arm = operation(report, "arm.move").getDefinition();
		auto validPose = [&]()
		{
			return arm.validateInput({ { "target", { pose }, "" }, { "speed_m_s", { 0.1 }, "m/s" }, { "tcp_id", { std::string("tip") }, "" } }).ok();
		};
		check(!validPose(), "C08 zero quaternion");
		pose["rotation_xyzw"] = { PropertyValue::_TyArray{ { 0.0 }, { 0.0 }, { 0.0 }, { 1.0 } } };
		check(validPose(), "valid pose");
		pose["translation_m"] = { PropertyValue::_TyArray{ { 0.0 } } };
		check(!validPose(), "C08 wrong dimension");
	}

	void assembly(const std::filesystem::path& dir, const std::filesystem::path& file)
	{
		BodyManager manager;
		BodyId d = manager.loadBody(dir / "robot_d.json").value();
		CapabilityAssembler assembler(manager);
		AssemblyInput input = simulationInput();
		ProviderPlan plan = loadProviderPlan(file, d).value();
		check(assembler.validatePlan(input, plan, manager.getBody(d).value()).valid() && !assembler.assemble(input, plan).m_validation.valid(), "C09 preflight only");
		for (const auto& [name, count] : std::map<std::string, size_t>{ { "a", 6 }, { "b", 6 }, { "c", 8 }, { "d", 2 }, { "custom", 0 } })
		{
			Fixture f(dir, file, name);
			AssemblyReport report = f.build();
			std::set<DefinitionKey> keys;
			for (const auto& item : report.m_instances)
			{
				keys.insert(item.getDefinitionKey());
				check(Availability::Available == item.assess(f.context()).value().m_status, item.getDefinitionKey().m_name);
			}
			check(report.m_validation.valid() && count == keys.size() && count == report.m_instances.size(), ("custom" == name ? "C11 " : "C10 ") + name);
			if ("d" == name)
			{
				check("NO_CAPABILITY" == report.find({ "arm.move" }).error().m_code, "no arm on D");
			}
		}
		Fixture f(dir, file);
		ProviderPlan original = f.m_plan;
		f.m_plan.m_bindings.front().m_type = "absent";
		check(!loadProviderPlan(dir / "missing.json", d).ok() && contains(f.validate(), "PROVIDER_UNKNOWN_TYPE"), "C12 unknown");
		f.m_plan = original;
		f.m_plan.m_bindings.push_back(original.m_bindings.front());
		check(contains(f.validate(), "PROVIDER_DUPLICATE_ID") && f.build().m_instances.empty(), "C13 duplicate provider");
		f.m_plan = original;
		f.m_plan.m_bindings.front().m_exports.push_back("capture");
		check(contains(f.validate(), "PROVIDER_EXPORT_UNKNOWN"), "C13 duplicate export");
		f.m_plan = original;
		ProviderBinding& camera = f.m_plan.m_bindings.front();
		camera.m_devices.clear();
		check(contains(f.validate(), "BINDING_ROLE_MISSING"), "C14 missing role");
		camera.m_devices["camera"] = DeviceId{ "absent" };
		check(contains(f.validate(), "BINDING_DEVICE_UNKNOWN"), "C14 missing device");
		camera.m_devices["camera"] = DeviceId{ "arm_main" };
		check(contains(f.validate(), "BINDING_TYPE_MISMATCH"), "C14 wrong device");
		camera = original.m_bindings.front();
		ProviderDescriptor& desc = f.m_input.m_types.at("sim.rgbd");
		desc.m_devices["right"].m_types = { "camera.rgbd", "arm.serial" };
		camera.m_devices["right"] = DeviceId{ "camera_front" };
		check(contains(f.validate(), "BINDING_DEVICE_REUSED"), "C15 aliases");
		camera.m_devices["right"] = DeviceId{ "arm_main" };
		desc.m_ancestors.emplace_back("right", "camera");
		check(contains(f.validate(), "BINDING_TOPOLOGY_MISMATCH"), "C16 wrong subtree");
		desc.m_ancestors.clear();
		desc.m_exports.front().m_roles.insert("right");
		desc.m_exports.front().m_resources["right"] = Access::Read;
		AssemblyReport report = f.build();
		const CapabilityInstance& close = operation(report, "jaw.close");
		const CapabilityInstance& open = operation(report, "jaw.open");
		check(close.getKey() != open.getKey() && close.getResourceClaims() == open.getResourceClaims() && close.getProviderRef() == open.getProviderRef(), "C17 shared tool");
		const CapabilityInstance& fused = operation(report, "camera.capture");
		f.update("arm_main", 1, Health::Fault, Activity::Idle);
		check(2 == fused.getDeviceRefs().size() && Availability::Unavailable == fused.assess(f.context()).value().m_status, "C20 fusion");
		ProviderBinding extra = camera;
		extra.m_id = "alternative";
		f.m_plan.m_bindings.push_back(extra);
		AssemblyReport multi = f.build();
		std::vector<CapabilityInstance> matches = multi.find({ "camera.capture" }).value();
		check(2 == matches.size() && "alternative" == matches.front().getProviderRef() && matches.front().getResourceClaims() == matches.back().getResourceClaims(), "C18 stable and shared");
		f.m_input.m_services.clear();
		check(contains(f.validate(), "BINDING_SERVICE_MISSING"), "C19 service");
	}

	void limits(Fixture& f)
	{
		ProviderBinding& binding = f.m_plan.m_bindings.back();
		ExportSpec& close = f.m_input.m_types.at("sim.parallel_jaw").m_exports.at(1);
		LimitSource& source = close.m_limits.at("opening_m");
		source.m_supported = Range{ "m", 0.01, 0.09 };
		binding.m_limits["opening_m"] = { "m", 0.03, 0.12 };
		AssemblyReport report = f.build();
		const CapabilityInstance& instance = operation(report, "jaw.close");
		EffectiveLimit limit = instance.getLimit("opening_m").value();
		check(3 == limit.m_sources.size() && 0.03 == limit.m_range.m_min && 0.09 == limit.m_range.m_max, "C21 intersection");
		auto eligible = [&](double value)
		{
			return instance.evaluateRequest(f.context(), { "jaw.close" }, { { "target_opening_m", { value }, "m" } }).value().m_eligible;
		};
		check(eligible(0.03) && eligible(0.09) && !eligible(0.091), "C22 endpoints");
		binding.m_limits["opening_m"].m_unit = "mm";
		check(contains(f.build().m_validation, "LIMIT_UNIT_MISMATCH"), "C23 unit");
		binding.m_limits["opening_m"] = { "m", 0.09, 0.1 };
		check(f.build().m_validation.valid(), "C24 single point");
		binding.m_limits["opening_m"].m_include_min = false;
		check(contains(f.build().m_validation, "LIMIT_EMPTY_INTERSECTION"), "C24 open point");
		binding.m_limits.clear();
		source.m_max_field = "not_given";
		AssemblyReport missing = f.build();
		check(Availability::Unknown == operation(missing, "jaw.close").assess(f.context()).value().m_status, "C23 unknown");
		const CapabilityInstance& arm = operation(missing, "arm.move");
		check(3 == arm.getLimit("rated_payload_kg").value().m_range.m_max && !arm.getLimit("net_payload_kg").ok(), "C25 no inferred net load");
	}

	class BrokenProvider final : public IProvider
	{
		ProviderDescriptor m_desc;

	public:
		explicit BrokenProvider(const ProviderDescriptor& desc) : m_desc(desc)
		{
		}

		const ProviderDescriptor& describe() const override
		{
			return m_desc;
		}

		ProviderSnapshot getSnapshot() const override
		{
			return {};
		}

		Result<ProviderSnapshot> prepare(const ProviderSnapshot&) override
		{
			return Error("PROVIDER_FAULT", "Simulated self-test failure");
		}

		Result<std::vector<ExportSpec>> describeOffers(const ProviderBinding&) const override
		{
			return Error("PROVIDER_FAULT", "No offers");
		}

		void retire() override
		{
		}
	};

	void state(Fixture& f, const std::filesystem::path& file)
	{
		AssemblyReport report = f.build();
		const CapabilityInstance& jaw = operation(report, "jaw.close");
		const CapabilityInstance& arm = operation(report, "arm.move");
		InstanceKey key = jaw.getKey();
		f.update("camera_front", 1, Health::Fault, Activity::Idle);
		AssessmentContext ctx = f.context();
		check(Availability::Unavailable == operation(report, "camera.capture").assess(ctx).value().m_status && Availability::Available == operation(report, "scene.observe").assess(ctx).value().m_status && Availability::Available == jaw.assess(ctx).value().m_status, "C26 isolation");
		ctx.m_providers.at("jaw_provider").m_phase = ProviderPhase::Fault;
		check(Availability::Unavailable == jaw.assess(ctx).value().m_status && Availability::Unavailable == operation(report, "jaw.open").assess(ctx).value().m_status, "C27 provider");
		f.update("gripper_main", 2, Health::Healthy, Activity::Busy);
		f.update("gripper_main", 3, Health::Healthy, Activity::Stopping);
		check(Availability::Busy == jaw.assess(f.context()).value().m_status, "C28 stopping");
		f.update("gripper_main", 4, Health::Warning, Activity::Idle);
		check(Availability::Restricted == jaw.assess(f.context()).value().m_status, "C29 warning");
		f.update("gripper_main", 5, Health::Degraded, Activity::Idle);
		check(Availability::Restricted == jaw.assess(f.context()).value().m_status, "C29 degraded");
		f.update("gripper_main", 6, Health::Healthy, Activity::Unknown);
		check(Availability::Unknown == jaw.assess(f.context()).value().m_status, "C29 unknown");
		f.update("gripper_main", 7, Health::Healthy, Activity::Idle);
		ctx = f.context(17);
		ctx.m_max_age = 10;
		ctx.m_providers.at("jaw_provider").m_sample_time = 12;
		check(Availability::Unknown == jaw.assess(ctx).value().m_status && Availability::Unknown == jaw.assess(f.context(6)).value().m_status, "C30 evidence");
		uint64_t revision = jaw.assess(f.context()).value().m_body_revision;
		StateUpdate ev;
		ev.m_ref = { key.m_body_id, key.m_epoch, DeviceId{ "camera_front" } };
		ev.m_source = "simulator";
		ev.m_seq = ev.m_sample_time = 8;
		ev.m_telemetry = PropertySet({ { "temperature_c", { 30.0 } } });
		check(f.m_manager.applyStateUpdate(ev).ok() && key == jaw.getKey() && revision < jaw.assess(f.context()).value().m_body_revision, "C31 unrelated telemetry");
		Assessment before = jaw.assess(f.context()).value();
		Assessment after = jaw.assess(f.context()).value();
		check(before.m_versions == after.m_versions && before.m_body_revision == after.m_body_revision && before.m_reasons == after.m_reasons && Availability::Available == after.m_status, "C36 read only");
		ProviderPlan single = f.m_plan;
		single.m_bindings = { f.m_plan.m_bindings.back() };
		AssemblyReport replaced = f.m_assembler.replaceProvider(f.m_input, single, 10);
		const CapabilityInstance& fresh = operation(replaced, "jaw.close");
		check(Availability::Stale == jaw.assess(f.context()).value().m_status && Availability::Available == fresh.assess(f.context()).value().m_status && Availability::Available == arm.assess(f.context()).value().m_status, "C33 provider generation");
		Body historical = *f.context().m_body;
		BodyId b = f.m_manager.loadBody(f.m_dir / "robot_b.json").value();
		check(f.m_manager.switchBody(b).ok(), "switch B");
		ProviderPlan plan = loadProviderPlan(file, b).value();
		AssemblyInput input = simulationInput();
		_TyProviderFactory factory = input.m_factory;
		input.m_factory = [factory](const ProviderDescriptor& info) -> std::unique_ptr<IProvider>
		{
			if ("sim.vacuum" == info.m_type)
			{
				return std::make_unique<BrokenProvider>(info);
			}
			return factory(info);
		};
		AssemblyReport failed = f.m_assembler.assemble(input, plan);
		check(contains(failed.m_validation, "PROVIDER_FAULT") && failed.m_instances.empty() && Availability::Stale == fresh.assess(f.context()).value().m_status, "C34 atomic failure");
		check(f.m_manager.switchBody(historical.getId()).ok() && Availability::Stale == arm.assess(f.context()).value().m_status, "C32 epoch");
		AssemblyReport active = f.build();
		check(f.m_manager.deactivateBody().ok() && historical.isActive() && Availability::Stale == operation(active, "jaw.close").assess(f.context()).value().m_status, "C35 deactivated");
	}
}

int main(int argc, char** argv)
{
	if (3 != argc)
	{
		return 2;
	}
	try
	{
		Fixture a(argv[1], argv[2]);
		contracts(a);
		discrete();
		assembly(argv[1], argv[2]);
		limits(a);
		Fixture fresh(argv[1], argv[2]);
		state(fresh, argv[2]);
	}
	catch (const std::exception& error)
	{
		std::cerr << "FAIL " << error.what() << "\n";
		return 1;
	}
	return 0;
}

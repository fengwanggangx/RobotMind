#pragma once
#include "worldJson.h"
#include <fstream>
#include <iostream>
#include <rapidjson/stringbuffer.h>
#include <rapidjson/writer.h>
#include <robotmind/adapters/simulation.h>
#include <robotmind/capability/runtime.h>
#include <robotmind/strategy/resolver.h>
#include <robotmind/world/model.h>

namespace robotmind::fixture
{
	using namespace strategy;
	using namespace world;
	using namespace world::input;

	template <class T>
	T checked(Result<T>&& result)
	{
		if (!result.ok())
		{
			throw result.error();
		}
		return std::move(result).value();
	}

	inline std::string readFile(const std::string& path)
	{
		std::ifstream file(path);
		require(file.good(), path);
		return std::string(std::istreambuf_iterator<char>(file), {});
	}

	struct Scenario
	{
		std::string m_body{ "c" }, m_object{ "box" };
		std::optional<double> m_mass{ 0.4 }, m_width{ 0.08 };
		bool m_jaw{ true }, m_cup{ true }, m_pose{ true }, m_supported{ true }, m_allowed{ true };
		bool m_reverse{}, m_extra{}, m_split{}, m_no_off{}, m_two_sources{};
	};

	struct Fixture
	{
		BodyManager m_manager;
		CapabilityRuntime m_runtime{ m_manager };
		Scenario m_case;
		WorldModel m_model;
		WorldScope m_scope;
		WorldConfig m_config;
		std::unique_ptr<ObservationPort> m_sensor;
		BindingProfile m_profile;
		std::shared_ptr<const CatalogSnapshot> m_catalog;

		BodyId load(const Scenario& scenario)
		{
			std::string path = "plan/V0.0.1/robot_" + scenario.m_body + ".json";
			if (!scenario.m_extra && !scenario.m_split)
			{
				return checked(m_manager.loadBody(path));
			}
			rapidjson::Document doc = parse(readFile(path));
			for (const char* name : { "devices", "nodes", "mounts" })
			{
				Value& items = doc[name];
				Value clone(items[items.Size() - 1], doc.GetAllocator());
				if (clone.HasMember("type"))
				{
					clone["id"].SetString("gripper_second");
				}
				else if (clone.HasMember("device_id"))
				{
					clone["id"].SetString("second_node");
					clone["device_id"].SetString("gripper_second");
				}
				else
				{
					clone["child"].SetString("second_node");
				}
				items.PushBack(clone, doc.GetAllocator());
			}
			rapidjson::StringBuffer buffer;
			rapidjson::Writer<rapidjson::StringBuffer> writer(buffer);
			doc.Accept(writer);
			return checked(m_manager.registerBody(checked(BodyLoader::loadFromString(buffer.GetString()))));
		}

		explicit Fixture(const Scenario& scenario) : m_case(scenario)
		{
			BodyId id = load(scenario);
			ProviderPlan plan = checked(loadProviderPlan("configs/providers.json", id));
			AssemblyInput input = simulationInput();
			if (scenario.m_extra || scenario.m_split)
			{
				const auto vIter = std::find_if(plan.m_bindings.begin(), plan.m_bindings.end(), [](const auto& item)
				{
					return "sim.parallel_jaw" == item.m_type;
				});
				require(plan.m_bindings.end() != vIter, "jaw");
				ProviderBinding extra = *vIter;
				extra.m_id = "alternate_jaw";
				extra.m_devices.at("jaw") = DeviceId{ "gripper_second" };
				extra.m_type = "sim.alternate";
				ProviderDescriptor desc = input.m_types.at(vIter->m_type);
				desc.m_type = extra.m_type;
				input.m_types.emplace(extra.m_type, desc);
				if (scenario.m_split)
				{
					extra.m_exports = { "open" };
					vIter->m_exports = { "close" };
				}
				plan.m_bindings.push_back(extra);
			}
			if (scenario.m_no_off)
			{
				for (auto& item : plan.m_bindings)
				{
					container::remove_at(item.m_exports, [](const auto& name)
					{
						return "off" == name;
					});
				}
			}
			if (scenario.m_reverse)
			{
				std::reverse(plan.m_bindings.begin(), plan.m_bindings.end());
			}
			checked(m_runtime.activateAndAssemble(input, plan, 0));
			ResolutionFrame frame = checked(m_runtime.captureResolutionFrame(0));
			m_profile = checked(parseProfile(readFile("configs/binding-profiles.json"), frame));
			if (scenario.m_extra || scenario.m_split)
			{
				Chain chain = m_profile.m_chains.at("gripper_main");
				chain.m_device = "gripper_second";
				chain.m_tool = "second";
				chain.m_tcp = "second_tcp";
				m_profile.m_chains.emplace(chain.m_device, std::move(chain));
			}
			m_catalog = std::make_shared<const CatalogSnapshot>(checked(compileCatalog(readFile("configs/skills.json"), readFile("configs/strategies.json"))));
			m_config = checked(parseWorld(readFile("configs/world.json")));
			m_config.m_object = scenario.m_object;
			m_config.m_zones.at("delivery").m_allowed = scenario.m_allowed;
			m_config.m_tools.clear();
			if (scenario.m_two_sources)
			{
				m_config.m_surfaces.insert("alternate");
				m_profile.m_coverage.insert("alternate");
			}
			for (const auto& [key, c] : m_profile.m_chains)
			{
				m_config.m_tools.insert(c.m_tool);
			}
			const RegistryScope& scope = m_profile.m_scope;
			m_scope = { scope.m_session, scope.m_epoch, m_config.m_revision, id.m_value, scope.m_config };
			checked(m_model.activate(m_scope, m_config, 0));
			std::unique_ptr<ObservationPort> body = checked(m_model.connect("body", 1));
			checked(body->ingest({ m_scope, 1, 0, 600, { { { "ready" }, frame.context().m_body->isActive() && frame.context().m_body->isHealthy() } } }, 0));
			m_sensor = checked(m_model.connect("sensor", 1));
		}

		StepRequest request(const std::string& skill = "PickUp") const
		{
			StepRequest req{ m_scope.m_body + "." + m_case.m_object + "." + skill, "t1", "s1", skill, 1, 9000, { { "o", { "Object", m_case.m_object } } }, {} };
			if ("LocateObject" != skill)
			{
				req.m_args["r"] = { "Body", m_scope.m_body };
			}
			if ("PickUp" == skill)
			{
				req.m_args["s"] = { "Surface", "source" };
				req.m_destination = EntityRef{ "Zone", "delivery" };
			}
			if ("PlaceObject" == skill)
			{
				req.m_args["z"] = { "Zone", "delivery" };
			}
			return req;
		}

		void sample(uint64_t seq, uint64_t now, const std::string& held)
		{
			SimWorld sim;
			Pose pose{ { 1 == seq ? 0.30 : 0.31, 0, held.empty() ? 0.1 : 0.2 }, { 0, 0, 0, 1 }, m_config.m_frame, m_config.m_calibration };
			sim.apply({ { "identity" }, true });
			if (m_case.m_pose)
			{
				sim.apply({ { "pose" }, pose });
			}
			sim.apply({ { "support", "source" }, held.empty() && m_case.m_supported });
			sim.apply({ { "occupied" }, !held.empty() });
			for (const auto& id : m_config.m_tools)
			{
				sim.apply({ { "engaged", id }, held == id });
				if (held == id)
				{
					sim.apply({ { "toolPose", id }, pose });
				}
			}
			if (m_case.m_mass.has_value())
			{
				sim.apply({ { "mass" }, *m_case.m_mass, "kg" });
			}
			if (m_case.m_width.has_value())
			{
				sim.apply({ { "width" }, *m_case.m_width, "m" });
			}
			sim.apply({ { "graspable" }, m_case.m_jaw });
			sim.apply({ { "suctionable" }, m_case.m_cup });
			Round round{ "scene", m_case.m_object, seq };
			checked(m_sensor->ingest(sim.sample(m_scope, m_config.m_sources.at("sensor").m_channels, seq, now, 600, round), now));
			checked(m_model.sealFrame(m_scope, round, now));
		}

		ResolutionContext context(const CombinationReport* pick = nullptr)
		{
			std::string held = nullptr == pick ? "" : pick->m_tool;
			sample(1, 0, held);
			if (nullptr != pick)
			{
				sample(2, 200, held);
			}
			ResolutionFrame frame = checked(m_runtime.captureResolutionFrame(200));
			ResourceView resources{ m_profile.m_scope, 1, 5000, {} };
			for (const auto& [key, entry] : frame.snapshot()->entries())
			{
				for (const auto& [id, mode] : entry.m_instance.getResourceClaims())
				{
					resources.m_records.try_emplace(id);
				}
			}
			std::optional<CarryView> carry;
			if (nullptr != pick)
			{
				CarryView state{ "carry1", "t1", m_case.m_object, "HELD", held, pick->m_tcp, "lease1", m_profile.m_scope, 1, m_profile.m_calibration, 4000, {}, pick->m_retain };
				for (const auto& [role, handle] : pick->m_roles)
				{
					InstanceHandle local{ state.m_scope, handle.m_key };
					local.m_key.m_epoch = state.m_scope.m_epoch;
					state.m_roles[role] = local;
				}
				for (const auto& [role, handle] : pick->m_witness)
				{
					InstanceHandle local{ state.m_scope, handle.m_key };
					local.m_key.m_epoch = state.m_scope.m_epoch;
					state.m_roles[role] = local;
				}
				for (const auto& id : state.m_retained)
				{
					resources.m_records.at(id).push_back({ state.m_id, state.m_lease, Access::Exclusive, state.m_until });
				}
				carry = std::move(state);
			}
			return { makeQuery(std::move(frame)), std::make_shared<StrategyResolver>(), checked(m_model.snapshot(200)), m_catalog, m_profile, std::move(resources), std::move(carry) };
		}
	};
}

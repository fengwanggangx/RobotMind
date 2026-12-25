#pragma once
#include <iostream>
#include <robotmind/capability/runtime.h>
#include <stdexcept>

namespace
{
	using namespace robotmind;
	std::filesystem::path directory, config;

	void require(bool ok, const std::string& name)
	{
		if (!ok)
		{
			throw std::runtime_error(name);
		}
	}

	void check(bool ok, const std::string& name)
	{
		require(ok, name);
		std::cout << "PASS " << name << "\n";
	}

	struct Control
	{
		size_t m_samples{ 0 };
		bool m_fail{ false };
		std::optional<ProviderPhase> m_phase;
		uint64_t m_revision{ 1 }, m_sample{ 0 };
	};

	class TestProvider final : public IProvider
	{
		std::unique_ptr<IProvider> m_base;
		std::shared_ptr<Control> m_control;

	public:
		TestProvider(std::unique_ptr<IProvider>&& base, std::shared_ptr<Control> control) : m_base(std::move(base)), m_control(std::move(control))
		{
		}

		const ProviderDescriptor& describe() const override
		{
			return m_base->describe();
		}

		Result<ProviderSnapshot> prepare(const ProviderSnapshot& context) override
		{
			if (m_control->m_fail)
			{
				return Error("PROVIDER_FAULT", "Injected");
			}
			return m_base->prepare(context);
		}

		ProviderSnapshot getSnapshot() const override
		{
			++m_control->m_samples;
			ProviderSnapshot value = m_base->getSnapshot();
			if (m_control->m_phase.has_value())
			{
				value.m_phase = *m_control->m_phase;
				value.m_sample_time = m_control->m_sample;
				value.m_revision = m_control->m_revision;
			}
			return value;
		}

		Result<std::vector<ExportSpec>> describeOffers(const ProviderBinding& binding) const override
		{
			return m_base->describeOffers(binding);
		}

		void retire() override
		{
			m_base->retire();
		}
	};

	struct Fixture
	{
		BodyManager m_manager;
		CapabilityRuntime m_runtime;
		AssemblyInput m_input{ simulationInput() };
		std::shared_ptr<Control> m_control{ std::make_shared<Control>() };
		ProviderPlan m_plan;
		uint64_t m_seq{ 0 };

		explicit Fixture(const std::string& name = "c", bool start = true, const SelectionPolicy& policy = {}) : m_runtime(m_manager, policy)
		{
			_TyProviderFactory factory = m_input.m_factory;
			m_input.m_factory = [factory, ctrl = m_control](const ProviderDescriptor& desc) -> std::unique_ptr<IProvider>
			{
				if ("sim.parallel_jaw" == desc.m_type || "sim.second" == desc.m_type)
				{
					return std::make_unique<TestProvider>(factory(desc), ctrl);
				}
				return factory(desc);
			};
			m_plan = load(name);
			if (start)
			{
				activate();
			}
		}

		ProviderPlan load(const std::string& name)
		{
			BodyId id = m_manager.loadBody(directory / ("robot_" + name + ".json")).value();
			return loadProviderPlan(config, id).value();
		}

		void activate()
		{
			require(RegistryMode::Ready == m_runtime.activateAndAssemble(m_input, m_plan, 0).value().m_mode, "activation");
		}

		_TySnapshot view() const
		{
			return m_runtime.snapshot();
		}

		InstanceHandle handle(const std::string& name) const
		{
			return view()->find({ name }).value().m_items.at(0);
		}

		ProviderRef ref(const std::string& id = "jaw_provider") const
		{
			return { view()->scope(), id, view()->providers().at(id), view()->structureRevision() };
		}

		ProviderPlan single() const
		{
			ProviderPlan plan = m_plan;
			container::remove_at(plan.m_bindings, [](const ProviderBinding& binding)
			{
				return "jaw_provider" != binding.m_id;
			});
			return plan;
		}

		Availability status(const std::string& name) const
		{
			return view()->entries().at(handle(name).m_key).m_assessment.m_status;
		}

		StateUpdate event(const std::string& id, uint64_t now)
		{
			StateUpdate ev;
			ev.m_ref = { view()->scope().m_body_id, view()->scope().m_epoch, DeviceId{ id } };
			ev.m_sample_time = now;
			ev.m_seq = ++m_seq;
			ev.m_source = "simulator";
			return ev;
		}

		UpdateReceipt health(const std::string& id, Health health, uint64_t now)
		{
			StateUpdate ev = event(id, now);
			ev.m_health = health;
			return m_runtime.applyDeviceUpdate(ev, now).value();
		}

		UpdateReceipt activity(Activity state, uint64_t now)
		{
			StateUpdate ev = event("gripper_main", now);
			ev.m_activity = state;
			return m_runtime.applyDeviceUpdate(ev, now).value();
		}
	};

}

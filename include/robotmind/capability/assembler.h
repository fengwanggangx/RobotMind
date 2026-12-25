#pragma once
#include <robotmind/body/manager.h>
#include <robotmind/capability/instance.h>

namespace robotmind
{
	struct AssemblyInput
	{
		std::vector<CapabilityDefinition> m_definitions;
		std::map<std::string, ProviderDescriptor> m_types;
		_TyServices m_services;
		_TyProviderFactory m_factory;
	};

	struct AssemblyReport
	{
		ValidationReport m_validation;
		std::vector<CapabilityInstance> m_instances;
		Result<std::vector<CapabilityInstance>> find(const DefinitionKey& minimum) const;
	};

	// One owner per BodyManager session. No registry, cached availability or driver access.
	class CapabilityAssembler
	{
		const BodyManager& m_manager;
		uint64_t m_session, m_next_generation{ 0 };
		std::map<std::string, std::unique_ptr<IProvider>> m_providers;
		AssemblyReport build(const AssemblyInput& input, const ProviderPlan& plan, uint64_t now, bool replaceOne);
		static Result<CapabilityInstance> bind(const Body& body, uint64_t session, const ProviderSnapshot& snapshot, const ProviderBinding& binding, const ProviderDescriptor& descriptor, const ExportSpec& offer, const CapabilityDefinition& definition, const _TyServices& services);

	public:
		explicit CapabilityAssembler(const BodyManager& manager);
		~CapabilityAssembler();
		void clearProviders();
		Result<Unit> withdrawProvider(const std::string& id, uint64_t generation);
		CapabilityAssembler(const CapabilityAssembler& arg) = delete;
		CapabilityAssembler& operator=(const CapabilityAssembler& arg) = delete;
		ValidationReport validatePlan(const AssemblyInput& input, const ProviderPlan& plan, const Body& body) const;
		AssemblyReport assemble(const AssemblyInput& input, const ProviderPlan& plan, uint64_t now = 0);
		AssemblyReport replaceProvider(const AssemblyInput& input, const ProviderPlan& single, uint64_t now);
		AssessmentContext context(const _TyServices& services, uint64_t now, std::optional<uint64_t> maxAge = {}) const;
	};

	AssemblyInput simulationInput();
}

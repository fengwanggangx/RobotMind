#pragma once
#include <robotmind/capability/registry.h>
#include <robotmind/ports/capability.h>

namespace robotmind
{
	struct ExportSelector
	{
		DefinitionKey m_definition;
		std::string m_provider_id, m_export_id;
		auto operator<=>(const ExportSelector&) const = default;
	};

	struct ExportCost
	{
		ExportSelector m_selector;
		double m_cost;
	};

	class SelectionPolicy
	{
		std::string m_id{ "stable-v1" };
		uint64_t m_revision{ 1 };
		uint32_t m_default_cost{ 0 };
		std::map<ExportSelector, uint32_t> m_costs;

	public:
		bool operator==(const SelectionPolicy&) const = default;

		const std::string& id() const
		{
			return m_id;
		}

		uint64_t revision() const
		{
			return m_revision;
		}

		uint32_t cost(const ExportSelector& key, bool& overridden) const;
		static Result<SelectionPolicy> create(const std::string& id, uint64_t revision, double defaultCost, const std::vector<ExportCost>& costs);
	};

	// Shared identity outlives the runtime while a frame or proposal is retained.
	struct ResolutionSession
	{
	};

	using _TySession = std::shared_ptr<const ResolutionSession>;

	class ResolutionFrame
	{
		friend class CapabilityRuntime;
		friend class BindingProposal;
		friend class CapabilityResolver;
		friend struct ResolverTestAccess;
		_TySession m_owner;
		_TySnapshot m_snapshot;
		AssessmentContext m_context;
		std::vector<Error> m_diagnostics;
		ResolutionFrame() = default;

	public:
		const _TySnapshot& snapshot() const
		{
			return m_snapshot;
		}

		const AssessmentContext& context() const
		{
			return m_context;
		}

		const std::vector<Error>& diagnostics() const
		{
			return m_diagnostics;
		}
	};

	_TyQuery makeQuery(ResolutionFrame frame);

	class BindingProposal
	{
		friend class CapabilityResolver;
		_TySession m_owner;
		SelectionPolicy m_policy;
		ResolutionRequest m_request;
		ResolutionStamp m_stamp;
		RegistryEntry m_entry;
		_TyValues m_inputs;
		std::optional<uint64_t> m_valid_before;
		BindingProposal(const ResolutionFrame& frame, const SelectionPolicy& policy, const ResolutionRequest& req, const ResolutionStamp& stamp, const RegistryEntry& entry, _TyValues&& inputs);

	public:
		InstanceHandle handle() const
		{
			return { m_stamp.m_scope, m_entry.m_instance.getKey() };
		}

		const _TyValues& inputs() const
		{
			return m_inputs;
		}

		const RegistryEntry& entry() const
		{
			return m_entry;
		}

		const ResolutionStamp& stamp() const
		{
			return m_stamp;
		}

		const ResolutionRequest& request() const
		{
			return m_request;
		}

		std::optional<uint64_t> validBefore() const
		{
			return m_valid_before;
		}
	};

	struct ResolutionDecision
	{
		ResolutionReport m_report;
		std::optional<BindingProposal> m_proposal;
	};

	struct RevalidationReport
	{
		InstanceHandle m_original;
		ResolutionStamp m_stamp;
		std::vector<Error> m_diagnostics;
		std::optional<CandidateReport> m_candidate;
		std::optional<BindingProposal> m_proposal;

		bool valid() const
		{
			return m_proposal.has_value();
		}
	};

	class CapabilityResolver
	{
		static Result<BindingProposal> bind(const ResolutionFrame& frame, const ResolutionRequest& req, const SelectionPolicy& policy, const ResolutionStamp& stamp, const RegistryEntry& entry);

	public:
		static Result<Unit> validate(const ResolutionRequest& req);
		static Result<ResolutionReport> probe(const ResolutionFrame& frame, const ResolutionRequest& req, const SelectionPolicy& policy);
		static Result<ResolutionDecision> select(const ResolutionFrame& frame, const ResolutionRequest& req, const SelectionPolicy& policy);
		static Result<RevalidationReport> revalidate(const ResolutionFrame& frame, const BindingProposal& proposal, const SelectionPolicy& policy);
	};

	const char* toString(ResolutionStatus status);
}

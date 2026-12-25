#pragma once
#include <robotmind/capability/registry.h>

namespace robotmind
{
	struct LimitDemand
	{
		std::string m_key;
		LimitKind m_kind{ LimitKind::Interval };
		std::variant<double, std::string, bool> m_value;
		std::string m_unit;
	};

	struct TraitDemand
	{
		bool m_require_repeatable{ false };
		std::set<Effect> m_effects{ Effect::ReadOnly, Effect::StateChange, Effect::Motion };
		std::set<Cancellation> m_cancellation{ Cancellation::NotSupported, Cancellation::BestEffort, Cancellation::ConfirmedStop };
	};

	struct CapabilityRequirement
	{
		DefinitionKey m_minimum;
		std::vector<Argument> m_args;
		std::vector<LimitDemand> m_limits;
		TraitDemand m_traits;
	};

	struct ResolutionOptions
	{
		std::optional<RegistryScope> m_expected_scope;
		std::optional<InstanceHandle> m_required, m_preferred;
		std::optional<uint64_t> m_deadline;
		std::vector<InstanceHandle> m_excluded;
	};

	struct ResolutionRequest
	{
		std::string m_request_id;
		CapabilityRequirement m_requirement;
		ResolutionOptions m_options;
	};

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

	enum class ResolutionStatus
	{
		Selected,
		NoCapability,
		VersionMismatch,
		DeadlineExceeded,
		ScopeChanged,
		RequiredBindingLost,
		WaitResource,
		NeedEvidence,
		NoEligible
	};
	enum class CheckResult
	{
		Pass,
		Fail,
		Unknown,
		NotEvaluated
	};

	struct ResolutionStamp
	{
		RegistryScope m_scope;
		uint64_t m_revision, m_structure_revision, m_body_revision, m_now;
		std::optional<uint64_t> m_max_age;
		std::string m_policy_id;
		uint64_t m_policy_revision;
	};

	struct RankKey
	{
		uint32_t m_penalty, m_cost;
		InstanceKey m_key;
		bool m_overridden{ false };
		bool operator<(const RankKey& other) const;
	};

	struct CandidateIssue
	{
		std::string m_stage;
		Error m_error;
		std::optional<Reason> m_reason;
	};

	struct CandidateReport
	{
		InstanceHandle m_handle;
		DefinitionKey m_definition;
		std::string m_implementation;
		RequestAssessment m_assessment;
		std::map<std::string, EffectiveLimit> m_limits;
		std::map<std::string, Access> m_resources;
		std::map<std::string, CheckResult> m_checks;
		std::vector<CandidateIssue> m_issues;
		std::optional<RankKey> m_rank;
		size_t m_position{ 0 };
		std::string m_deciding_field;
		bool m_eligible{ false }, m_busy{ false }, m_unknown{ false }, m_blocked{ false };
	};

	struct ResolutionReport
	{
		std::string m_request_id;
		ResolutionStamp m_stamp;
		ResolutionStatus m_status{ ResolutionStatus::NoEligible };
		std::set<DefinitionKey> m_versions;
		std::vector<CandidateReport> m_candidates;
		std::vector<InstanceHandle> m_order;
		std::optional<InstanceHandle> m_selected;
		std::map<std::string, size_t> m_reason_counts;
		std::vector<Error> m_diagnostics;
	};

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

#pragma once
#include <robotmind/domain/definition.h>
#include <tuple>

namespace robotmind
{
	struct Range
	{
		bool below(double value) const
		{
			return m_min.has_value() && (value < *m_min || (value == *m_min && !m_include_min));
		}

		bool above(double value) const
		{
			return m_max.has_value() && (value > *m_max || (value == *m_max && !m_include_max));
		}

		bool operator==(const Range&) const = default;
		std::string m_unit;
		std::optional<double> m_min, m_max;
		bool m_include_min{ true }, m_include_max{ true };
		std::set<std::string> m_choices;
		std::optional<bool> m_allowed;
	};

	enum class Availability
	{
		Stale,
		Unavailable,
		Unknown,
		Restricted,
		Busy,
		Available
	};

	struct InstanceKey
	{
		BodyId m_body_id;
		uint64_t m_epoch;
		std::string m_provider_id;
		uint64_t m_generation;
		std::string m_export_id;
		bool operator==(const InstanceKey&) const = default;
	};

	struct LimitEvidence
	{
		std::string m_source, m_path;
		uint64_t m_revision;
		Range m_range;
	};

	struct EffectiveLimit
	{
		LimitSpec m_spec;
		Range m_range;
		bool m_known{ true };
		std::vector<LimitEvidence> m_sources;
	};

	struct BoundDevice
	{
		DeviceRef m_ref;
		NodeId m_node;
	};

	struct Reason
	{
		Availability m_status;
		std::string m_role, m_id, m_code;
		uint64_t m_revision;
		auto operator<=>(const Reason&) const = default;
	};

	struct Assessment
	{
		InstanceKey m_key;
		Availability m_status{ Availability::Available };
		uint64_t m_body_revision{ 0 }, m_evaluated_at{ 0 };
		std::optional<uint64_t> m_valid_until;
		std::map<std::string, uint64_t> m_versions;
		std::vector<Reason> m_reasons;
	};

	struct RequestAssessment
	{
		Assessment m_availability;
		bool m_contract_match{ false }, m_input_valid{ false }, m_limit_match{ false }, m_eligible{ false };
		std::vector<Error> m_errors;
		bool m_limits_checked{ false };
	};

	enum class RegistryMode
	{
		Empty,
		Pending,
		Ready,
		Invalid,
		Closed
	};

	struct RegistryScope
	{
		uint64_t m_session{ 0 };
		BodyId m_body_id;
		uint64_t m_epoch{ 0 };
		std::string m_config;
		bool operator==(const RegistryScope&) const = default;
	};

	struct InstanceHandle
	{
		RegistryScope m_scope;
		InstanceKey m_key;
		bool operator==(const InstanceHandle&) const = default;
	};

	struct KeyOrder
	{
		bool operator()(const InstanceKey& a, const InstanceKey& b) const
		{
			return std::tie(a.m_body_id.m_value, a.m_epoch, a.m_provider_id, a.m_generation, a.m_export_id) < std::tie(b.m_body_id.m_value, b.m_epoch, b.m_provider_id, b.m_generation, b.m_export_id);
		}
	};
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
}

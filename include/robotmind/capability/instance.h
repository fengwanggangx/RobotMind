#pragma once
#include <robotmind/provider/provider.h>

namespace robotmind
{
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

	struct AssessmentContext
	{
		uint64_t m_session{ 0 }, m_now{ 0 };
		std::optional<uint64_t> m_max_age;
		std::optional<Body> m_body;
		std::map<std::string, ProviderSnapshot> m_providers;
		_TyServices m_services;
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

	class CapabilityInstance
	{
		friend class CapabilityAssembler;
		InstanceKey m_key;
		uint64_t m_session, m_built_at;
		std::string m_body_revision, m_implementation_version;
		CapabilityDefinition m_definition;
		std::map<std::string, BoundDevice> m_devices;
		std::map<std::string, std::pair<std::string, DefinitionKey>> m_services;
		std::map<std::string, EffectiveLimit> m_limits;
		std::map<std::string, Access> m_resources;
		CapabilityInstance(const InstanceKey& key, uint64_t session, const Body& body, const std::string& version, const CapabilityDefinition& definition);

	public:
		const InstanceKey& getKey() const
		{
			return m_key;
		}

		const DefinitionKey& getDefinitionKey() const
		{
			return m_definition.getKey();
		}

		const CapabilityDefinition& getDefinition() const
		{
			return m_definition;
		}

		const std::string& getProviderRef() const
		{
			return m_key.m_provider_id;
		}

		const std::string& getImplementationVersion() const
		{
			return m_implementation_version;
		}

		uint64_t getBuiltAt() const
		{
			return m_built_at;
		}

		const std::map<std::string, BoundDevice>& getDeviceRefs() const
		{
			return m_devices;
		}

		const std::map<std::string, std::pair<std::string, DefinitionKey>>& getServiceRefs() const
		{
			return m_services;
		}

		const std::map<std::string, EffectiveLimit>& getLimits() const
		{
			return m_limits;
		}

		const std::map<std::string, Access>& getResourceClaims() const
		{
			return m_resources;
		}

		Result<EffectiveLimit> getLimit(const std::string& key) const;
		Result<Unit> checkScope(const AssessmentContext& ctx) const;
		Result<Assessment> assess(const AssessmentContext& ctx) const;
		Result<RequestAssessment> evaluateRequest(const AssessmentContext& ctx, const DefinitionKey& requirement, const std::vector<Argument>& args) const;
	};

	const char* toString(Availability status);
}

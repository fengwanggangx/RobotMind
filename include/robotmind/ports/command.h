#pragma once
#include <robotmind/ports/resolution.h>

namespace robotmind::execution
{
	using strategy::_TyClaims;
	using world::ImpactKind;
	using world::ObservationBatch;
	using _TyArgs = std::vector<Argument>;

	struct Lease
	{
		RegistryScope m_scope;
		std::string m_id, m_task, m_owner;
		_TyClaims m_claims;
		std::map<std::string, uint64_t> m_tokens;
		uint64_t m_issued{}, m_until{}, m_revision{};
		bool operator==(const Lease&) const = default;
	};

	struct Identity
	{
		InstanceHandle m_endpoint;
		std::string m_task, m_step, m_stage, m_role;
		uint64_t m_attempt{}, m_id{};
		bool operator==(const Identity&) const = default;
	};

	struct Command
	{
		Identity m_identity;
		DefinitionKey m_operation;
		_TyArgs m_args;
		std::string m_tool, m_object;
		uint64_t m_at{}, m_deadline{}, m_authority{};
		std::vector<Lease> m_leases;
		std::optional<ImpactKind> m_effect;
		bool operator==(const Command&) const = default;
	};

	struct Reply
	{
		Identity m_identity;
		uint64_t m_seq{}, m_sample{};
		std::string m_state, m_impact;
		bool m_still{};
		_TyArgs m_output;
		std::optional<ObservationBatch> m_batch;
		bool operator==(const Reply&) const = default;
	};

	PropertyValue observations(const ObservationBatch& batch, const std::string& object, const std::string& source);
}

#include <limits>
#include <robotmind/capability/resolver.h>

namespace robotmind
{
	namespace
	{
		bool validDefinition(const DefinitionKey& key)
		{
			return !key.m_name.empty() && 0 < key.m_major && 0 <= key.m_minor;
		}

		bool validCost(double cost)
		{
			return std::isfinite(cost) && 0 <= cost && cost <= std::numeric_limits<uint32_t>::max() && std::floor(cost) == cost;
		}

		bool finiteValue(const PropertyValue& value)
		{
			const double* number = std::get_if<double>(&value.m_value);
			if (nullptr != number)
			{
				return std::isfinite(*number);
			}
			const _TyValues* object = std::get_if<_TyValues>(&value.m_value);
			if (nullptr != object)
			{
				for (const auto& [key, child] : *object)
				{
					if (!finiteValue(child))
					{
						return false;
					}
				}
			}
			const PropertyValue::_TyArray* array = std::get_if<PropertyValue::_TyArray>(&value.m_value);
			return nullptr == array || std::all_of(array->begin(), array->end(), finiteValue);
		}

		bool validDemand(const LimitDemand& demand)
		{
			switch (demand.m_kind)
			{
			case LimitKind::Interval: {
				const double* value = std::get_if<double>(&demand.m_value);
				return nullptr != value && std::isfinite(*value) && ("rated_payload_kg" != demand.m_key || *value >= 0);
			}
			case LimitKind::Choices: {
				const std::string* value = std::get_if<std::string>(&demand.m_value);
				return nullptr != value && !value->empty();
			}
			case LimitKind::Permission:
				return std::holds_alternative<bool>(demand.m_value) && std::get<bool>(demand.m_value);
			}
			return false;
		}
	}

	Result<SelectionPolicy> SelectionPolicy::create(const std::string& id, uint64_t revision, double defaultCost, const std::vector<ExportCost>& costs)
	{
		if (id.empty() || 0 == revision || !validCost(defaultCost))
		{
			return Error("INVALID_SELECTION_POLICY", "Invalid identity or default cost", id);
		}
		SelectionPolicy policy;
		policy.m_id = id;
		policy.m_revision = revision;
		policy.m_default_cost = static_cast<uint32_t>(defaultCost);
		for (const auto& item : costs)
		{
			const ExportSelector& key = item.m_selector;
			if (!validDefinition(key.m_definition) || key.m_export_id.empty() || key.m_provider_id.empty() || !validCost(item.m_cost) || !policy.m_costs.emplace(key, static_cast<uint32_t>(item.m_cost)).second)
			{
				return Error("INVALID_SELECTION_POLICY", "Invalid or duplicate export cost", key.m_export_id, key.m_provider_id);
			}
		}
		return policy;
	}

	uint32_t SelectionPolicy::cost(const ExportSelector& key, bool& overridden) const
	{
		uint32_t result = m_default_cost;
		overridden = container::try_vfind(m_costs, key, result);
		return result;
	}

	bool RankKey::operator<(const RankKey& other) const
	{
		if (m_penalty != other.m_penalty)
		{
			return m_penalty < other.m_penalty;
		}
		if (m_cost != other.m_cost)
		{
			return m_cost < other.m_cost;
		}
		return KeyOrder{}(m_key, other.m_key);
	}

	Result<Unit> CapabilityResolver::validate(const ResolutionRequest& req)
	{
		const CapabilityRequirement& need = req.m_requirement;
		if (req.m_request_id.empty() || !validDefinition(need.m_minimum) || need.m_traits.m_effects.empty() || need.m_traits.m_cancellation.empty())
		{
			return Error("INVALID_REQUIREMENT", "Missing request identity, contract or allowed traits");
		}
		std::set<std::string> names;
		for (const auto& arg : need.m_args)
		{
			if (arg.m_name.empty() || !names.insert(arg.m_name).second || !finiteValue(arg.m_value))
			{
				return Error("INVALID_REQUIREMENT", "Empty, duplicate or non-finite argument", arg.m_name);
			}
		}
		names.clear();
		for (const auto& demand : need.m_limits)
		{
			if (demand.m_key.empty() || !names.insert(demand.m_key).second || !validDemand(demand))
			{
				return Error("INVALID_REQUIREMENT", "Invalid or duplicate demand", demand.m_key);
			}
		}
		const ResolutionOptions& opts = req.m_options;
		if ((opts.m_required.has_value() && (opts.m_preferred.has_value() || container::with(opts.m_excluded, *opts.m_required) || (opts.m_expected_scope.has_value() && *opts.m_expected_scope != opts.m_required->m_scope))) || (opts.m_preferred.has_value() && container::with(opts.m_excluded, *opts.m_preferred)))
		{
			return Error("INVALID_RESOLUTION_OPTIONS", "Contradictory handle constraints");
		}
		return Unit{};
	}

	const char* toString(ResolutionStatus status)
	{
		switch (status)
		{
		case ResolutionStatus::Selected:
			return "SELECTED";
		case ResolutionStatus::NoCapability:
			return "NO_CAPABILITY";
		case ResolutionStatus::VersionMismatch:
			return "VERSION_MISMATCH";
		case ResolutionStatus::DeadlineExceeded:
			return "DEADLINE_EXCEEDED";
		case ResolutionStatus::ScopeChanged:
			return "SCOPE_CHANGED";
		case ResolutionStatus::RequiredBindingLost:
			return "REQUIRED_BINDING_LOST";
		case ResolutionStatus::WaitResource:
			return "WAIT_RESOURCE";
		case ResolutionStatus::NeedEvidence:
			return "NEED_EVIDENCE";
		case ResolutionStatus::NoEligible:
			return "NO_ELIGIBLE";
		}
		return "UNKNOWN";
	}
}

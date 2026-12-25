#pragma once
#include <functional>
#include <memory>
#include <robotmind/capability/definition.h>

namespace robotmind
{
	enum class ProviderPhase
	{
		Created,
		Preparing,
		Ready,
		Fault,
		Retired
	};

	struct ProviderSnapshot
	{
		std::string m_id;
		BodyId m_body_id;
		uint64_t m_epoch{ 0 }, m_generation{ 0 }, m_revision{ 0 }, m_sample_time{ 0 };
		ProviderPhase m_phase{ ProviderPhase::Created };
		std::vector<Diagnostic> m_diagnostics;
	};

	struct ServiceSnapshot
	{
		DefinitionKey m_contract;
		std::optional<bool> m_online;
		uint64_t m_revision{ 0 }, m_sample_time{ 0 };
	};

	using _TyServices = std::map<std::string, ServiceSnapshot>;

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

	struct LimitSource
	{
		bool operator==(const LimitSource&) const = default;
		std::string m_role, m_min_field, m_max_field;
		std::optional<Range> m_supported;
		std::string m_value_field;
	};

	struct DeviceRole
	{
		bool operator==(const DeviceRole&) const = default;
		std::set<std::string> m_types;
		bool m_allow_shared{ false };
		std::vector<std::string> m_properties;
	};

	struct ExportSpec
	{
		bool operator==(const ExportSpec&) const = default;
		std::string m_id;
		DefinitionKey m_definition;
		std::set<std::string> m_roles;
		std::map<std::string, LimitSource> m_limits;
		std::map<std::string, Access> m_resources;
	};

	struct ProviderDescriptor
	{
		bool operator==(const ProviderDescriptor&) const = default;
		std::string m_type, m_version;
		std::map<std::string, DeviceRole> m_devices;
		std::map<std::string, DefinitionKey> m_services;
		std::vector<std::pair<std::string, std::string>> m_ancestors;
		std::vector<ExportSpec> m_exports;
	};

	struct ProviderBinding
	{
		std::string m_id, m_type;
		std::map<std::string, DeviceId> m_devices;
		std::map<std::string, std::string> m_services;
		std::vector<std::string> m_exports;
		std::map<std::string, Range> m_limits;
	};

	struct ProviderPlan
	{
		BodyId m_body_id;
		std::string m_revision;
		std::vector<ProviderBinding> m_bindings;
	};

	class IProvider
	{
	public:
		virtual ~IProvider() = default;
		virtual const ProviderDescriptor& describe() const = 0;
		virtual Result<ProviderSnapshot> prepare(const ProviderSnapshot& context) = 0;
		virtual ProviderSnapshot getSnapshot() const = 0;
		virtual Result<std::vector<ExportSpec>> describeOffers(const ProviderBinding& binding) const = 0;
		virtual void retire() = 0;
		ValidationReport validateBinding(const ProviderBinding& binding, const Body& body, const _TyServices& services) const;
	};

	using _TyProviderFactory = std::function<std::unique_ptr<IProvider>(const ProviderDescriptor&)>;
	Result<ProviderPlan> loadProviderPlan(const std::filesystem::path& path, const BodyId& id);
}

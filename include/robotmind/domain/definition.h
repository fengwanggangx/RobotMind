#pragma once
#include <compare>
#include <robotmind/core/types.h>
#include <set>

namespace robotmind
{
	using _TyValues = PropertyValue::_TyObject;

	struct DefinitionKey
	{
		std::string m_name;
		int m_major{ 1 }, m_minor{ 0 };
		auto operator<=>(const DefinitionKey&) const = default;
		bool supports(const DefinitionKey& minimum) const;
	};

	enum class FieldType
	{
		Boolean,
		Integer,
		Number,
		String,
		Pose,
		Frame,
		Names,
		Observations
	};
	enum class Effect
	{
		ReadOnly,
		StateChange,
		Motion
	};
	enum class Cancellation
	{
		NotSupported,
		BestEffort,
		ConfirmedStop
	};
	enum class Access
	{
		Read,
		Exclusive
	};

	struct ParameterSpec
	{
		std::string m_name;
		FieldType m_type{ FieldType::String };
		std::string m_unit;
		bool m_required{ true };
		std::optional<PropertyValue> m_default;
		std::optional<double> m_min, m_max;
		std::set<std::string> m_choices;
		std::optional<bool> m_expected;
	};

	enum class LimitKind
	{
		Interval,
		Choices,
		Permission
	};

	struct LimitSpec
	{
		std::string m_key, m_unit, m_parameter;
		LimitKind m_kind{ LimitKind::Interval };
	};

	struct ExecutionTraits
	{
		Effect m_effect{ Effect::ReadOnly };
		bool m_repeatable{ true };
		Cancellation m_cancel{ Cancellation::BestEffort };
	};

	struct DefinitionSpec
	{
		DefinitionKey m_key;
		std::string m_completion, m_exclusions;
		std::vector<ParameterSpec> m_inputs, m_outputs;
		std::vector<LimitSpec> m_limits;
		std::map<std::string, Access> m_resources;
		ExecutionTraits m_execution;
		std::vector<std::string> m_errors{ "NO_FEEDBACK", "TIMEOUT", "DEPENDENCY_LOST" };
	};

	struct Argument
	{
		std::string m_name;
		PropertyValue m_value;
		std::string m_unit;
		bool operator==(const Argument&) const = default;
	};

	class CapabilityDefinition
	{
		DefinitionSpec m_spec;

	public:
		explicit CapabilityDefinition(DefinitionSpec spec) : m_spec(std::move(spec))
		{
		}

		const DefinitionKey& getKey() const
		{
			return m_spec.m_key;
		}

		const DefinitionSpec& getSemantics() const
		{
			return m_spec;
		}

		const std::vector<LimitSpec>& getLimits() const
		{
			return m_spec.m_limits;
		}

		const std::vector<ParameterSpec>& getInputs() const
		{
			return m_spec.m_inputs;
		}

		const std::vector<ParameterSpec>& getOutputs() const
		{
			return m_spec.m_outputs;
		}

		const std::vector<std::string>& getErrors() const
		{
			return m_spec.m_errors;
		}

		const ExecutionTraits& getExecutionTraits() const
		{
			return m_spec.m_execution;
		}

		const std::map<std::string, Access>& getResourceRoles() const
		{
			return m_spec.m_resources;
		}

		bool matches(const DefinitionKey& minimum) const
		{
			return getKey().supports(minimum);
		}

		ValidationReport validateDefinition() const;
		Result<_TyValues> validateInput(const std::vector<Argument>& values) const;
		Result<_TyValues> validateOutput(const std::vector<Argument>& values) const;
	};

	std::vector<CapabilityDefinition> standardDefinitions();
}

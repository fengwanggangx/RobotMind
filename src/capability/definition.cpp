#include <regex>
#include <robotmind/capability/definition.h>

namespace robotmind
{
	bool DefinitionKey::supports(const DefinitionKey& minimum) const
	{
		return m_name == minimum.m_name && m_major == minimum.m_major && minimum.m_major > 0 && minimum.m_minor >= 0 && m_minor >= minimum.m_minor;
	}

	namespace
	{
		using _TyArray = PropertyValue::_TyArray;

		bool numeric(const PropertyValue& value, double& number)
		{
			const double* d = std::get_if<double>(&value.m_value);
			if (nullptr != d)
			{
				number = *d;
				return std::isfinite(number);
			}
			const int64_t* i = std::get_if<int64_t>(&value.m_value);
			if (nullptr == i)
			{
				return false;
			}
			number = static_cast<double>(*i);
			return number < 0x1p63 && *i == static_cast<int64_t>(number);
		}

		bool hasString(const _TyValues& fields, const std::string& key)
		{
			const auto mIter = fields.find(key);
			if (fields.end() == mIter)
			{
				return false;
			}
			const std::string* s = std::get_if<std::string>(&mIter->second.m_value);
			return nullptr != s && !s->empty();
		}

		bool hasTime(const _TyValues& fields, const std::string& key)
		{
			const auto mIter = fields.find(key);
			if (fields.end() == mIter)
			{
				return false;
			}
			const int64_t* t = std::get_if<int64_t>(&mIter->second.m_value);
			return nullptr != t && *t >= 0;
		}

		bool spatial(const _TyValues& fields, const std::string& key, size_t count)
		{
			const auto mIter = fields.find(key);
			if (fields.end() == mIter)
			{
				return false;
			}
			const _TyArray* array = std::get_if<_TyArray>(&mIter->second.m_value);
			if (nullptr == array || count != array->size())
			{
				return false;
			}
			double sum = 0;
			for (const auto& item : *array)
			{
				double v = 0;
				if (!numeric(item, v))
				{
					return false;
				}
				sum += v * v;
			}
			return 4 != count || std::abs(std::sqrt(sum) - 1) <= 1e-6;
		}

		bool validValue(const ParameterSpec& spec, PropertyValue& value)
		{
			const _TyValues* fields = std::get_if<_TyValues>(&value.m_value);
			switch (spec.m_type)
			{
			case FieldType::Number:
			case FieldType::Integer: {
				double n = 0;
				if (!numeric(value, n) || (spec.m_min.has_value() && n < *spec.m_min) || (spec.m_max.has_value() && n > *spec.m_max))
				{
					return false;
				}
				if (FieldType::Integer == spec.m_type)
				{
					if (n < -0x1p63 || n >= 0x1p63 || n != std::trunc(n))
					{
						return false;
					}
					value.m_value = static_cast<int64_t>(n);
				}
				else
				{
					value.m_value = n;
				}
				return true;
			}
			case FieldType::Boolean: {
				const bool* b = std::get_if<bool>(&value.m_value);
				return nullptr != b && (!spec.m_expected.has_value() || *spec.m_expected == *b);
			}
			case FieldType::String: {
				const std::string* s = std::get_if<std::string>(&value.m_value);
				return nullptr != s && !s->empty() && (spec.m_choices.empty() || container::with(spec.m_choices, *s));
			}
			case FieldType::Pose:
			case FieldType::Frame:
				if (nullptr == fields || !hasString(*fields, "frame_id") || !hasTime(*fields, "sample_time_ms") || !hasString(*fields, "calibration_revision"))
				{
					return false;
				}
				if (FieldType::Pose == spec.m_type)
				{
					return 5 == fields->size() && spatial(*fields, "translation_m", 3) && spatial(*fields, "rotation_xyzw", 4);
				}
				return 7 == fields->size() && hasString(*fields, "source") && hasString(*fields, "body_id") && hasString(*fields, "format") && hasTime(*fields, "epoch") && std::get<int64_t>(fields->at("epoch").m_value) > 0;
			case FieldType::Names:
			case FieldType::Observations: {
				const _TyArray* list = std::get_if<_TyArray>(&value.m_value);
				if (nullptr == list || (list->empty() && "predicates" == spec.m_name))
				{
					return false;
				}
				for (const auto& item : *list)
				{
					if (FieldType::Names == spec.m_type)
					{
						const std::string* name = std::get_if<std::string>(&item.m_value);
						if (nullptr == name || name->empty())
						{
							return false;
						}
					}
					else
					{
						const _TyValues* record = std::get_if<_TyValues>(&item.m_value);
						if (nullptr == record || !hasString(*record, "object_id") || !hasString(*record, "predicate") || !hasString(*record, "source") || !hasTime(*record, "sample_time_ms") || !container::with(*record, "value"))
						{
							return false;
						}
					}
				}
				return true;
			}
			}
			return false;
		}

		Result<_TyValues> normalize(const std::vector<ParameterSpec>& specs, const std::vector<Argument>& values, const std::string& code)
		{
			_TyValues result;
			for (const auto& arg : values)
			{
				const auto vIter = std::ranges::find(specs, arg.m_name, &ParameterSpec::m_name);
				if (specs.end() == vIter || arg.m_unit != vIter->m_unit || !result.emplace(arg.m_name, arg.m_value).second)
				{
					return Error(code, "Unknown, duplicate or incorrectly dimensioned field", arg.m_name);
				}
			}
			for (const auto& spec : specs)
			{
				const auto mIter = result.find(spec.m_name);
				if (result.end() == mIter)
				{
					if (spec.m_required)
					{
						return Error(code, "Missing field", spec.m_name);
					}
					if (spec.m_default.has_value())
					{
						PropertyValue fallback = *spec.m_default;
						if (!validValue(spec, fallback))
						{
							return Error(code, "Invalid default", spec.m_name);
						}
						result.emplace(spec.m_name, std::move(fallback));
					}
				}
				else if (!validValue(spec, mIter->second))
				{
					return Error(code, "Invalid field value", spec.m_name);
				}
			}
			return result;
		}
	}

	ValidationReport CapabilityDefinition::validateDefinition() const
	{
		ValidationReport report;
		static const std::regex pattern("^[a-z][a-z0-9_]*(\\.[a-z][a-z0-9_]*)+$");
		const DefinitionKey& key = getKey();
		if (!std::regex_match(key.m_name, pattern) || key.m_major < 1 || key.m_minor < 0 || m_spec.m_completion.empty() || m_spec.m_exclusions.empty() || m_spec.m_errors.empty())
		{
			report.m_errors.emplace_back("CAPABILITY_INVALID_SPEC", "Missing contract or invalid version", key.m_name);
		}
		for (const std::vector<ParameterSpec>* fields : { &m_spec.m_inputs, &m_spec.m_outputs })
		{
			std::set<std::string> names;
			for (const auto& field : *fields)
			{
				bool bad = field.m_name.empty() || !names.insert(field.m_name).second;
				bool number = FieldType::Number == field.m_type || FieldType::Integer == field.m_type;
				bad = bad || (!number && (!field.m_unit.empty() || field.m_min.has_value() || field.m_max.has_value())) || !std::isfinite(field.m_min.value_or(0)) || !std::isfinite(field.m_max.value_or(0));
				bad = bad || (field.m_min.has_value() && field.m_max.has_value() && *field.m_min > *field.m_max) || (!field.m_choices.empty() && FieldType::String != field.m_type) || (field.m_expected.has_value() && FieldType::Boolean != field.m_type);
				if (field.m_default.has_value())
				{
					PropertyValue value = *field.m_default;
					bad = bad || field.m_required || !validValue(field, value);
				}
				if (bad)
				{
					report.m_errors.emplace_back("CAPABILITY_INVALID_SPEC", "Invalid parameter", field.m_name);
				}
			}
		}
		std::set<std::string> keys;
		for (const auto& limit : m_spec.m_limits)
		{
			const auto vIter = std::ranges::find(m_spec.m_inputs, limit.m_parameter, &ParameterSpec::m_name);
			FieldType expected = LimitKind::Interval == limit.m_kind ? FieldType::Number : LimitKind::Choices == limit.m_kind ? FieldType::String
			                                                                                                                  : FieldType::Boolean;
			if (limit.m_key.empty() || !keys.insert(limit.m_key).second || (!limit.m_parameter.empty() && (m_spec.m_inputs.end() == vIter || limit.m_unit != vIter->m_unit || expected != vIter->m_type)))
			{
				report.m_errors.emplace_back("CAPABILITY_INVALID_SPEC", "Invalid limit reference", limit.m_key);
			}
		}
		return report;
	}

	Result<_TyValues> CapabilityDefinition::validateInput(const std::vector<Argument>& values) const
	{
		return normalize(getInputs(), values, "CAPABILITY_INVALID_INPUT");
	}

	Result<_TyValues> CapabilityDefinition::validateOutput(const std::vector<Argument>& values) const
	{
		Result<_TyValues> out = normalize(getOutputs(), values, "CAPABILITY_INVALID_OUTPUT");
		if (!out.ok())
		{
			return out.error();
		}
		const _TyValues& fields = out.value();
		if (container::with(fields, std::string("stop_reason")) && container::with(fields, std::string("contact")) && std::holds_alternative<std::string>(fields.at("stop_reason").m_value) && "CONTACT" == std::get<std::string>(fields.at("stop_reason").m_value))
		{
			const bool* contact = std::get_if<bool>(&fields.at("contact").m_value);
			if (nullptr == contact || !*contact)
			{
				return Error("CAPABILITY_INVALID_OUTPUT", "Contact stop requires positive feedback", "contact");
			}
		}
		return out;
	}
}

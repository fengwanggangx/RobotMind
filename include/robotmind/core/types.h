#pragma once
#include <cmath>
#include <cstdint>
#include <map>
#include <optional>
#include <robotmind/common/container.h>
#include <string>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

namespace robotmind
{
	template <class Tag>
	struct Id
	{
		std::string m_value;

		bool operator==(const Id&) const = default;

		bool operator<(const Id& other) const
		{
			return m_value < other.m_value;
		}
	};

	struct NodeId : Id<NodeId>
	{
	};

	struct DeviceId : Id<DeviceId>
	{
	};

	struct BodyId : Id<BodyId>
	{
	};

	struct Error
	{
		std::string m_code;
		std::string m_message;
		std::string m_path;
		std::string m_related_id;
		std::string m_module;
		std::string m_details;

		Error(const std::string& code, const std::string& message, const std::string& path = "", const std::string& id = "", const std::string& details = "") : m_code(code), m_message(message), m_path(path), m_related_id(id), m_module(code.substr(0, code.find('_'))), m_details(details)
		{
		}
	};

	struct Unit
	{
	};

	template <class T>
	class [[nodiscard]] Result
	{
		std::variant<T, Error> m_data;

	public:
		Result(T&& value) : m_data(std::move(value))
		{
		}

		Result(const T& value) : m_data(value)
		{
		}

		Result(const Error& err) : m_data(err)
		{
		}

		bool ok() const
		{
			return std::holds_alternative<T>(m_data);
		}

		const T& value() const&
		{
			return std::get<T>(m_data);
		}

		T value() &&
		{
			return std::get<T>(std::move(m_data));
		}

		const Error& error() const&
		{
			return std::get<Error>(m_data);
		}

		Error error() &&
		{
			return std::get<Error>(std::move(m_data));
		}
	};

	struct PropertyValue
	{
		using _TyArray = std::vector<PropertyValue>;
		using _TyObject = std::map<std::string, PropertyValue>;
		std::variant<bool, int64_t, double, std::string, _TyArray, _TyObject> m_value;
		bool operator==(const PropertyValue&) const = default;
	};

	class PropertySet
	{
		PropertyValue::_TyObject m_values;

	public:
		PropertySet() = default;

		explicit PropertySet(PropertyValue::_TyObject&& values) : m_values(std::move(values))
		{
		}

		size_t size() const
		{
			return m_values.size();
		}

		bool empty() const
		{
			return m_values.empty();
		}

		bool has(const std::string& key) const
		{
			return container::with(m_values, key);
		}

		std::vector<std::string> keys() const
		{
			std::vector<std::string> out;
			out.reserve(size());
			for (const auto& v : m_values)
			{
				out.push_back(v.first);
			}
			return out;
		}

		Result<PropertyValue> get(const std::string& key) const
		{
			const auto mIter = m_values.find(key);
			if (m_values.end() == mIter)
			{
				return Error("DEVICE_PROPERTY_NOT_FOUND", "Unknown property", key);
			}
			return mIter->second;
		}
		enum class ValueType
		{
			Boolean,
			Integer,
			Double,
			String,
			Array,
			Object
		};

		Result<ValueType> getType(const std::string& key) const
		{
			const auto mIter = m_values.find(key);
			if (m_values.end() == mIter)
			{
				return Error("DEVICE_PROPERTY_NOT_FOUND", "Unknown property", key);
			}
			return static_cast<ValueType>(mIter->second.m_value.index());
		}

		template <class T>
		Result<T> getAs(const std::string& key) const
		{
			const auto mIter = m_values.find(key);
			if (m_values.end() == mIter)
			{
				return Error("DEVICE_PROPERTY_NOT_FOUND", "Unknown property", key);
			}
			const PropertyValue& prop = mIter->second;
			const T* exact = std::get_if<T>(&prop.m_value);
			if (nullptr != exact)
			{
				return *exact;
			}
			if constexpr (std::is_same_v<T, double>)
			{
				const int64_t* number = std::get_if<int64_t>(&prop.m_value);
				if (nullptr != number)
				{
					double d = static_cast<double>(*number);
					if (d < 0x1p63 && *number == static_cast<int64_t>(d))
					{
						return d;
					}
				}
			}
			if constexpr (std::is_same_v<T, int64_t>)
			{
				const double* number = std::get_if<double>(&prop.m_value);
				if (nullptr != number && *number >= -0x1p63 && *number < 0x1p63 && *number == std::trunc(*number))
				{
					return static_cast<int64_t>(*number);
				}
			}
			return Error("DEVICE_PROPERTY_TYPE_MISMATCH", "Unexpected property type", key);
		}

		template <class T>
		Result<T> getOrDefault(const std::string& key, const T& fallback) const
		{
			if (!has(key))
			{
				return fallback;
			}
			return getAs<T>(key);
		}
	};

	struct DeviceRef
	{
		BodyId m_body_id;
		uint64_t m_epoch{ 0 };
		DeviceId m_device_id;
	};

	struct ValidationReport
	{
		std::vector<Error> m_errors, m_warnings;

		bool valid() const
		{
			return m_errors.empty();
		}
	};
}

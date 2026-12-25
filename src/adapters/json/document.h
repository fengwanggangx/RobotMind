#pragma once
#include <rapidjson/document.h>
#include <robotmind/core/types.h>
#include <set>
#include <string_view>

namespace robotmind::json
{
	using rapidjson::Value;

	inline std::string text(const Value& value)
	{
		return std::string(value.GetString(), value.GetStringLength());
	}

	inline std::string optionalText(const Value& v, const char* key)
	{
		return v.HasMember(key) ? text(v[key]) : std::string();
	}

	inline void checkTree(const Value& v, const std::string& path, size_t depth)
	{
		if (depth > 96 || v.IsNull() || (v.IsUint64() && !v.IsInt64()) || (v.IsString() && std::string_view(v.GetString(), v.GetStringLength()).find('\0') != std::string_view::npos))
		{
			throw Error("BODY_CONFIG_INVALID", "Unsupported value or nesting depth", path);
		}
		if (v.IsObject())
		{
			std::set<std::string> seen;
			for (const auto& item : v.GetObject())
			{
				std::string name = text(item.name);
				if (!seen.insert(name).second || std::string::npos != name.find('\0'))
				{
					throw Error("BODY_CONFIG_INVALID", "Duplicate or invalid key", path + "." + name);
				}
				checkTree(item.value, path + "." + name, depth + 1);
			}
		}
		if (v.IsArray())
		{
			size_t index = 0;
			for (const auto& item : v.GetArray())
			{
				checkTree(item, path + "[" + std::to_string(index++) + "]", depth + 1);
			}
		}
	}

}

#pragma once
#include "document.h"
#include <robotmind/ports/world.h>

namespace robotmind::world::input
{
	using rapidjson::Value;

	inline void require(bool valid, const std::string& path)
	{
		if (!valid)
		{
			throw Error("INVALID_CONFIG", "Invalid or missing field", path);
		}
	}

	inline rapidjson::Document parse(const std::string& json)
	{
		rapidjson::Document doc;
		doc.Parse<rapidjson::kParseValidateEncodingFlag | rapidjson::kParseFullPrecisionFlag | rapidjson::kParseIterativeFlag>(json.data(), json.size());
		require(!doc.HasParseError() && std::string::npos == json.find('\0'), "$");
		json::checkTree(doc, "$", 0);
		return doc;
	}

	inline void fields(const Value& obj, const std::string& path, std::initializer_list<std::string_view> names)
	{
		require(obj.IsObject(), path);
		for (const auto& v : obj.GetObject())
		{
			std::string key = json::text(v.name);
			require(container::with(names, std::string_view(key)), path + "." + key);
		}
	}

	inline const Value& field(const Value& obj, const char* name, const std::string& path)
	{
		require(obj.IsObject() && obj.HasMember(name), path + "." + name);
		return obj[name];
	}

	inline std::string text(const Value& obj, const char* name, const std::string& path)
	{
		const Value& value = field(obj, name, path);
		require(value.IsString() && 0 != value.GetStringLength(), path + "." + name);
		return json::text(value);
	}

	inline uint64_t integer(const Value& obj, const char* name, const std::string& path)
	{
		const Value& value = field(obj, name, path);
		require(value.IsUint64(), path + "." + name);
		return value.GetUint64();
	}

	inline double number(const Value& obj, const char* name, const std::string& path)
	{
		const Value& value = field(obj, name, path);
		require(value.IsNumber() && std::isfinite(value.GetDouble()), path + "." + name);
		return value.GetDouble();
	}

	inline bool flag(const Value& obj, const char* name, const std::string& path)
	{
		const Value& value = field(obj, name, path);
		require(value.IsBool(), path + "." + name);
		return value.GetBool();
	}

	inline const Value& array(const Value& obj, const char* name, const std::string& path)
	{
		const Value& value = field(obj, name, path);
		require(value.IsArray(), path + "." + name);
		return value;
	}

	template <size_t N>
	std::array<double, N> coordinates(const Value& obj, const char* name, const std::string& path)
	{
		const Value& values = array(obj, name, path);
		require(N == values.Size(), path + "." + name);
		std::array<double, N> out{};
		size_t index = 0;
		for (const auto& value : values.GetArray())
		{
			require(value.IsNumber() && std::isfinite(value.GetDouble()), path + "." + name);
			out[index++] = value.GetDouble();
		}
		return out;
	}
}

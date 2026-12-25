#include "document.h"
#include <fstream>
#include <robotmind/provider/provider.h>
#include <sstream>

namespace robotmind
{
	namespace
	{
		using json::text;
		using rapidjson::Value;

		void fields(const Value& v, const std::set<std::string>& allowed)
		{
			if (!v.IsObject())
			{
				throw Error("PROVIDER_CONFIG_INVALID", "Expected object");
			}
			for (const auto& field : v.GetObject())
			{
				std::string name = text(field.name);
				if (!container::with(allowed, name))
				{
					throw Error("PROVIDER_CONFIG_INVALID", "Unknown field", name);
				}
			}
		}

		const Value& require(const Value& v, const char* key)
		{
			if (!v.IsObject() || !v.HasMember(key))
			{
				throw Error("PROVIDER_CONFIG_INVALID", "Missing field", key);
			}
			return v[key];
		}

		std::string nameOf(const Value& v)
		{
			if (!v.IsString() || 0 == v.GetStringLength())
			{
				throw Error("PROVIDER_CONFIG_INVALID", "Expected nonempty string");
			}
			return text(v);
		}

		ProviderBinding parseBinding(const Value& v)
		{
			fields(v, { "provider_id", "type_id", "devices", "services", "exports", "limits" });
			ProviderBinding binding;
			binding.m_id = nameOf(require(v, "provider_id"));
			binding.m_type = nameOf(require(v, "type_id"));
			const Value& exports = require(v, "exports");
			if (!exports.IsArray())
			{
				throw Error("PROVIDER_CONFIG_INVALID", "Expected exports array");
			}
			for (const auto& item : exports.GetArray())
			{
				binding.m_exports.push_back(nameOf(item));
			}
			for (const std::string& key : std::vector<std::string>{ "devices", "services", "limits" })
			{
				if (!v.HasMember(key.c_str()))
				{
					continue;
				}
				const Value& map = v[key.c_str()];
				if (!map.IsObject())
				{
					throw Error("PROVIDER_CONFIG_INVALID", "Expected role map", key);
				}
				for (const auto& item : map.GetObject())
				{
					std::string role = nameOf(item.name);
					const Value& value = item.value;
					if ("devices" == key)
					{
						binding.m_devices.emplace(role, DeviceId{ nameOf(value) });
					}
					else if ("services" == key)
					{
						binding.m_services.emplace(role, nameOf(value));
					}
					else
					{
						fields(value, { "unit", "min", "max", "choices", "allowed" });
						Range& range = binding.m_limits[role];
						if (value.HasMember("choices"))
						{
							const Value& options = value["choices"];
							if (!options.IsArray() || options.Empty())
							{
								throw Error("PROVIDER_CONFIG_INVALID", "Expected nonempty choices", role);
							}
							for (const auto& option : options.GetArray())
							{
								range.m_choices.insert(nameOf(option));
							}
						}
						if (value.HasMember("allowed"))
						{
							if (!value["allowed"].IsBool())
							{
								throw Error("PROVIDER_CONFIG_INVALID", "Expected boolean", role);
							}
							range.m_allowed = value["allowed"].GetBool();
						}
						if (value.HasMember("unit"))
						{
							range.m_unit = nameOf(value["unit"]);
						}
						if (!value.HasMember("min") && !value.HasMember("max") && range.m_choices.empty() && !range.m_allowed.has_value())
						{
							throw Error("PROVIDER_CONFIG_INVALID", "Empty limit", role);
						}
						for (const char* bound : { "min", "max" })
						{
							if (!value.HasMember(bound))
							{
								continue;
							}
							if (!value[bound].IsNumber())
							{
								throw Error("PROVIDER_CONFIG_INVALID", "Expected numeric limit", role);
							}
							("min" == std::string_view(bound) ? range.m_min : range.m_max) = value[bound].GetDouble();
						}
					}
				}
			}
			return binding;
		}
	}

	Result<ProviderPlan> loadProviderPlan(const std::filesystem::path& path, const BodyId& id)
	{
		std::ifstream file(path, std::ios::binary);
		if (!file.is_open())
		{
			return Error("PROVIDER_CONFIG_MISSING", "Cannot open provider plan", path.string());
		}
		std::ostringstream stream;
		stream << file.rdbuf();
		std::string data = stream.str();
		if (data.starts_with("\xef\xbb\xbf"))
		{
			data.erase(0, 3);
		}
		rapidjson::Document doc;
		doc.Parse<rapidjson::kParseIterativeFlag | rapidjson::kParseValidateEncodingFlag | rapidjson::kParseFullPrecisionFlag>(data.data(), data.size());
		if (doc.HasParseError() || data.find('\0') != std::string::npos)
		{
			return Error("PROVIDER_CONFIG_INVALID", "Invalid JSON", path.string());
		}
		try
		{
			json::checkTree(doc, "$", 0);
			fields(doc, { "schema_version", "bodies" });
			if ("1.0" != nameOf(require(doc, "schema_version")))
			{
				return Error("PROVIDER_SCHEMA_UNSUPPORTED", "Expected version 1.0");
			}
			const Value& body = require(require(doc, "bodies"), id.m_value.c_str());
			fields(body, { "revision", "providers" });
			ProviderPlan plan;
			plan.m_body_id = id;
			plan.m_revision = nameOf(require(body, "revision"));
			const Value& providers = require(body, "providers");
			if (!providers.IsArray())
			{
				return Error("PROVIDER_CONFIG_INVALID", "Expected providers array");
			}
			for (const auto& v : providers.GetArray())
			{
				plan.m_bindings.push_back(parseBinding(v));
			}
			return plan;
		}
		catch (const Error& err)
		{
			return Error("PROVIDER_CONFIG_INVALID", err.m_message, err.m_path, id.m_value);
		}
	}
}

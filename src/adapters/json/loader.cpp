#include "document.h"
#include "schema.h"
#include <fstream>
#include <rapidjson/document.h>
#include <rapidjson/error/en.h>
#include <rapidjson/schema.h>
#include <rapidjson/stringbuffer.h>
#include <robotmind/body/body.h>
#include <sstream>

namespace robotmind
{
	namespace
	{
		using rapidjson::Value;

		using json::checkTree;
		using json::optionalText;
		using json::text;

		PropertyValue property(const Value& v)
		{
			if (v.IsBool())
			{
				return { v.GetBool() };
			}
			if (v.IsInt64())
			{
				return { v.GetInt64() };
			}
			if (v.IsNumber())
			{
				return { v.GetDouble() };
			}
			if (v.IsString())
			{
				return { text(v) };
			}
			if (v.IsArray())
			{
				PropertyValue::_TyArray out;
				out.reserve(v.Size());
				for (const auto& item : v.GetArray())
				{
					out.push_back(property(item));
				}
				return { std::move(out) };
			}
			PropertyValue::_TyObject out;
			for (const auto& item : v.GetObject())
			{
				out.emplace(text(item.name), property(item.value));
			}
			return { std::move(out) };
		}

		PropertySet bag(const Value& v, const char* key)
		{
			if (!v.HasMember(key))
			{
				return {};
			}
			return PropertySet(std::get<PropertyValue::_TyObject>(property(v[key]).m_value));
		}

		void describe(const Value& v, Descriptor& info)
		{
			info.m_name = text(v["name"]);
			info.m_description = optionalText(v, "description");
			info.m_revision = optionalText(v, "revision");
			if (v.HasMember("model"))
			{
				info.m_model = text(v["model"]);
			}
			if (v.HasMember("tags"))
			{
				for (const auto& tag : v["tags"].GetArray())
				{
					info.m_tags.push_back(text(tag));
				}
			}
			info.m_properties = bag(v, "properties");
			info.m_limits = bag(v, "limits");
			info.m_metadata = bag(v, "metadata");
		}

		BodyConfig decode(const Value& doc)
		{
			static const std::map<std::string, DeviceCategory> categories = { { "sensor", DeviceCategory::Sensor }, { "actuator", DeviceCategory::Actuator }, { "controller", DeviceCategory::Controller }, { "computing", DeviceCategory::Computing }, { "power", DeviceCategory::Power }, { "communication", DeviceCategory::Communication }, { "interface", DeviceCategory::Interface }, { "mechanism", DeviceCategory::Mechanism }, { "other", DeviceCategory::Other } };
			BodyConfig cfg;
			const Value& body = doc["body"];
			describe(body, cfg.m_body);
			cfg.m_body.m_id.m_value = text(body["id"]);
			cfg.m_body.m_root_node.m_value = text(body["root_node"]);
			cfg.m_extensions = bag(doc, "extensions");
			for (const auto& v : doc["devices"].GetArray())
			{
				auto& [info, required] = cfg.m_devices.emplace_back();
				describe(v, info);
				info.m_id.m_value = text(v["id"]);
				info.m_type = text(v["type"]);
				info.m_category = categories.at(text(v["category"]));
				info.m_serial_number = optionalText(v, "serial_number");
				info.m_manufacturer = optionalText(v, "manufacturer");
				required = v["required"].GetBool();
			}
			for (const auto& v : doc["nodes"].GetArray())
			{
				BodyNode& node = cfg.m_nodes.emplace_back();
				node.m_id.m_value = text(v["id"]);
				node.m_name = text(v["name"]);
				if (v.HasMember("device_id"))
				{
					node.m_device_id = DeviceId{ text(v["device_id"]) };
				}
				node.m_properties = bag(v, "properties");
				node.m_metadata = bag(v, "metadata");
			}
			for (const auto& v : doc["mounts"].GetArray())
			{
				MountRelation& mount = cfg.m_mounts.emplace_back();
				mount.m_child.m_value = text(v["child"]);
				mount.m_parent.m_value = text(v["parent"]);
				mount.m_detachable = v["detachable"].GetBool();
				mount.m_movable = "movable" == text(v["motion_type"]);
				if (v.HasMember("transform"))
				{
					Transform& pose = mount.m_transform.emplace();
					const Value& t = v["transform"];
					size_t index = 0;
					for (const auto& item : t["translation_m"].GetArray())
					{
						pose.m_translation_m.at(index++) = item.GetDouble();
					}
					index = 0;
					for (const auto& item : t["rotation_xyzw"].GetArray())
					{
						pose.m_rotation_xyzw.at(index++) = item.GetDouble();
					}
				}
			}
			return cfg;
		}

		Result<BodyConfig> parse(const std::string& json)
		{
			rapidjson::Document doc;
			doc.Parse<rapidjson::kParseIterativeFlag | rapidjson::kParseValidateEncodingFlag | rapidjson::kParseFullPrecisionFlag>(json.data(), json.size());
			if (doc.HasParseError() || std::string::npos != json.find('\0'))
			{
				size_t pos = doc.GetErrorOffset();
				std::string prefix = json.substr(0, pos);
				size_t last = prefix.rfind('\n');
				return Error("BODY_CONFIG_INVALID", doc.HasParseError() ? rapidjson::GetParseError_En(doc.GetParseError()) : "Embedded NUL", "$", "", "line " + std::to_string(1 + std::count(prefix.begin(), prefix.end(), '\n')) + ", column " + std::to_string(pos - (std::string::npos == last ? 0 : last + 1) + 1));
			}
			try
			{
				checkTree(doc, "$", 0);
			}
			catch (const Error& e)
			{
				return e;
			}
			if (doc.IsObject() && doc.HasMember("schema_version") && (!doc["schema_version"].IsString() || "1.0" != text(doc["schema_version"])))
			{
				return Error("BODY_SCHEMA_UNSUPPORTED", "Expected schema_version 1.0", "$.schema_version");
			}
			static const rapidjson::SchemaDocument schema(rapidjson::Document().Parse(bodySchema));
			rapidjson::SchemaValidator validator(schema);
			if (!doc.Accept(validator))
			{
				rapidjson::StringBuffer path;
				validator.GetInvalidDocumentPointer().Stringify(path);
				std::string field = path.GetString();
				std::string code = "BODY_CONFIG_INVALID";
				if (field.starts_with("/devices/"))
				{
					if (field.ends_with("/id"))
					{
						code = "DEVICE_INVALID_ID";
					}
					if (field.ends_with("/category"))
					{
						code = "DEVICE_INVALID_CATEGORY";
					}
					if (field.ends_with("/type"))
					{
						code = "DEVICE_INVALID_TYPE";
					}
				}
				if (field.find("/transform") != std::string::npos)
				{
					code = "BODY_INVALID_TRANSFORM";
				}
				std::string jsonPath = "$", token;
				std::istringstream input(field);
				while (std::getline(input, token, '/'))
				{
					if (!token.empty())
					{
						jsonPath += std::string::npos == token.find_first_not_of("0123456789") ? "[" + token + "]" : "." + token;
					}
				}
				const char* keyword = validator.GetInvalidSchemaKeyword();
				return Error(code, "Schema violation", jsonPath, "", nullptr != keyword ? keyword : "unknown");
			}
			return decode(doc);
		}

		Result<BodyConfig> readConfig(const std::filesystem::path& path)
		{
			std::ifstream file(path, std::ios::binary);
			if (!file.is_open())
			{
				return Error("BODY_CONFIG_INVALID", "Cannot open file", path.string());
			}
			std::ostringstream buffer;
			buffer << file.rdbuf();
			if (file.bad())
			{
				return Error("BODY_CONFIG_INVALID", "Cannot read file", path.string());
			}
			std::string data = buffer.str();
			if (data.starts_with("\xef\xbb\xbf"))
			{
				data.erase(0, 3);
			}
			return parse(data);
		}
	}

	Result<Body> BodyLoader::loadFromString(const std::string& json)
	{
		Result<BodyConfig> result = parse(json);
		if (!result.ok())
		{
			return result.error();
		}
		return loadFromConfig(std::move(result).value());
	}

	Result<Body> BodyLoader::loadFromFile(const std::filesystem::path& path)
	{
		Result<BodyConfig> result = readConfig(path);
		if (!result.ok())
		{
			return result.error();
		}
		return loadFromConfig(std::move(result).value());
	}

	ValidationReport BodyLoader::validateFile(const std::filesystem::path& path)
	{
		Result<BodyConfig> result = readConfig(path);
		if (!result.ok())
		{
			return { { result.error() }, {} };
		}
		return BodyValidator::validate(result.value());
	}
}

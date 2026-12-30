#include "worldJson.h"
namespace robotmind::world
{
	using namespace input;
	namespace
	{
		_TyNames names(const Value& obj, const char* name, const std::string& path)
		{
			_TyNames out;
			for (const auto& value : array(obj, name, path).GetArray())
			{
				require(value.IsString() && 0 != value.GetStringLength() && out.insert(json::text(value)).second, path + "." + name);
			}
			return out;
		}
	}

	Result<WorldConfig> parseWorld(const std::string& json)
	{
		try
		{
			rapidjson::Document doc = parse(json);
			fields(doc, "$", { "schema_version", "world_config_revision", "world_frame", "calibration_revision", "object", "surfaces", "tools", "zones", "sources", "edges", "rules", "tolerances" });
			require(1 == integer(doc, "schema_version", "$"), "$.schema_version");
			WorldConfig cfg;
			cfg.m_revision = integer(doc, "world_config_revision", "$");
			cfg.m_frame = text(doc, "world_frame", "$");
			cfg.m_object = text(doc, "object", "$");
			cfg.m_surfaces = names(doc, "surfaces", "$");
			cfg.m_tools = names(doc, "tools", "$");
			if (doc.HasMember("calibration_revision"))
			{
				cfg.m_calibration = integer(doc, "calibration_revision", "$");
			}
			if (doc.HasMember("rules"))
			{
				const Value& rules = doc["rules"];
				std::string path = "$.rules";
				fields(rules, path, { "stable_min_ms", "stable_max_m", "holding_relative_max_m", "holding_angle_rad", "max_pair_gap_ms" });
				cfg.m_stable_min_ms = integer(rules, "stable_min_ms", path);
				cfg.m_stable_max_m = number(rules, "stable_max_m", path);
				cfg.m_max_gap = integer(rules, "max_pair_gap_ms", path);
				cfg.m_relative = number(rules, "holding_relative_max_m", path);
				if (rules.HasMember("holding_angle_rad"))
				{
					cfg.m_angle = number(rules, "holding_angle_rad", path);
				}
			}
			if (doc.HasMember("tolerances"))
			{
				const Value& tolerances = doc["tolerances"];
				require(tolerances.IsObject(), "$.tolerances");
				for (const auto& item : tolerances.GetObject())
				{
					cfg.m_tolerances.emplace(json::text(item.name), number(tolerances, item.name.GetString(), "$.tolerances"));
				}
			}
			if (doc.HasMember("edges"))
			{
				for (const auto& value : array(doc, "edges", "$").GetArray())
				{
					std::string path = "$.edges." + text(value, "id", "$.edges");
					fields(value, path, { "id", "parent", "xyz_m", "xyzw", "dynamic" });
					Edge edge;
					edge.m_transform = { coordinates<3>(value, "xyz_m", path), coordinates<4>(value, "xyzw", path), text(value, "parent", path), cfg.m_calibration };
					edge.m_dynamic = flag(value, "dynamic", path);
					require(cfg.m_edges.emplace(text(value, "id", path), std::move(edge)).second, path);
				}
			}
			for (const auto& value : array(doc, "zones", "$").GetArray())
			{
				std::string id = text(value, "id", "$.zones");
				std::string path = "$.zones." + id;
				fields(value, path, { "id", "frame_id", "min_xyz_m", "max_xyz_m", "support_surface", "placement_allowed" });
				Zone zone{ coordinates<3>(value, "min_xyz_m", path), coordinates<3>(value, "max_xyz_m", path), text(value, "frame_id", path), text(value, "support_surface", path), flag(value, "placement_allowed", path) };
				require(cfg.m_zones.emplace(id, std::move(zone)).second, path);
			}
			for (const auto& value : array(doc, "sources", "$").GetArray())
			{
				std::string id = text(value, "id", "$.sources");
				std::string path = "$.sources." + id;
				fields(value, path, { "id", "authority", "channels", "max_ttl_ms", "min_confidence", "provider_id", "generation" });
				Source source;
				source.m_channels = names(value, "channels", path);
				source.m_max_ttl = integer(value, "max_ttl_ms", path);
				std::string authority = text(value, "authority", path);
				require("primary" == authority || "diagnostic" == authority, path + ".authority");
				source.m_primary = "primary" == authority;
				if (value.HasMember("generation"))
				{
					source.m_generation = integer(value, "generation", path);
				}
				if (value.HasMember("provider_id"))
				{
					source.m_provider = text(value, "provider_id", path);
				}
				if (value.HasMember("min_confidence"))
				{
					source.m_min_confidence = number(value, "min_confidence", path);
				}
				require(cfg.m_sources.emplace(id, std::move(source)).second, path);
			}
			Result<Unit> checked = validate(cfg);
			if (!checked.ok())
			{
				return checked.error();
			}
			return cfg;
		}
		catch (const Error& err)
		{
			return err;
		}
	}
}

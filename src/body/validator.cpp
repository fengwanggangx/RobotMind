#include <regex>
#include <robotmind/body/body.h>

namespace robotmind
{
	static void checkProperties(const Descriptor& info, const std::string& path, ValidationReport& report)
	{
		for (const auto& key : info.m_properties.keys())
		{
			if ("dof" == key || "finger_count" == key || "cup_count" == key || key.ends_with("_px"))
			{
				Result<int64_t> v = info.m_properties.getAs<int64_t>(key);
				if (!v.ok() || v.value() <= 0)
				{
					report.m_errors.emplace_back("DEVICE_INVALID_PROPERTY", "Expected positive integer", path + ".properties." + key);
				}
			}
			if ("mass_kg" == key || "reach_m" == key || "frame_rate_hz" == key)
			{
				Result<double> v = info.m_properties.getAs<double>(key);
				if (!v.ok() || !std::isfinite(v.value()) || v.value() < 0 || ("mass_kg" != key && 0 == v.value()))
				{
					report.m_errors.emplace_back("DEVICE_INVALID_PROPERTY", "Invalid physical value", path + ".properties." + key);
				}
			}
		}
		for (const auto& key : info.m_limits.keys())
		{
			if (!key.starts_with("min_") && !key.starts_with("max_"))
			{
				continue;
			}
			Result<double> v = info.m_limits.getAs<double>(key);
			std::string suffix = key.substr(4);
			bool nonnegative = "payload_kg" == suffix || "opening_m" == suffix || "depth_m" == suffix || "speed_m_s" == suffix;
			if (!v.ok() || !std::isfinite(v.value()) || (nonnegative && v.value() < 0))
			{
				report.m_errors.emplace_back("DEVICE_INVALID_LIMIT", "Invalid numerical limit", path + ".limits." + key);
				continue;
			}
			if (key.starts_with("min_"))
			{
				Result<double> upper = info.m_limits.getAs<double>("max_" + suffix);
				if (upper.ok() && v.value() > upper.value())
				{
					report.m_errors.emplace_back("DEVICE_INVALID_LIMIT", "Minimum exceeds maximum", path + ".limits." + key);
				}
			}
		}
	}

	ValidationReport BodyValidator::validate(const BodyConfig& cfg)
	{
		ValidationReport report;
		static const std::regex idPattern("^[a-z][a-z0-9_]{0,63}$");
		static const std::regex typePattern("^[a-z][a-z0-9_]*(\\.[a-z][a-z0-9_]*)*$");
		const NodeId& root = cfg.m_body.m_root_node;
		if (!std::regex_match(cfg.m_body.m_id.m_value, idPattern) || cfg.m_body.m_name.empty() || cfg.m_body.m_revision.empty() || cfg.m_devices.empty())
		{
			report.m_errors.emplace_back("BODY_CONFIG_INVALID", "Invalid identity or empty device list", "$.body");
		}
		checkProperties(cfg.m_body, "$.body", report);
		std::set<DeviceId> devices, mapped;
		std::set<NodeId> nodes, visited;
		std::map<NodeId, NodeId> parents;
		size_t index = 0;
		for (const auto& [info, required] : cfg.m_devices)
		{
			std::string path = "$.devices[" + std::to_string(index++) + "]";
			if (!devices.insert(info.m_id).second)
			{
				report.m_errors.emplace_back("DEVICE_DUPLICATE_ID", "Duplicate device", path + ".id", info.m_id.m_value);
			}
			if (!std::regex_match(info.m_id.m_value, idPattern))
			{
				report.m_errors.emplace_back("DEVICE_INVALID_ID", "Invalid device id", path + ".id");
			}
			if (!std::regex_match(info.m_type, typePattern))
			{
				report.m_errors.emplace_back("DEVICE_INVALID_TYPE", "Invalid type", path + ".type");
			}
			if (info.m_name.empty())
			{
				report.m_errors.emplace_back("BODY_CONFIG_INVALID", "Missing name", path + ".name");
			}
			checkProperties(info, path, report);
		}
		index = 0;
		for (const auto& node : cfg.m_nodes)
		{
			std::string path = "$.nodes[" + std::to_string(index++) + "]";
			if (!std::regex_match(node.m_id.m_value, idPattern) || node.m_name.empty())
			{
				report.m_errors.emplace_back("BODY_CONFIG_INVALID", "Invalid node identity", path);
			}
			if (!nodes.insert(node.m_id).second)
			{
				report.m_errors.emplace_back("BODY_DUPLICATE_NODE", "Duplicate node", path + ".id", node.m_id.m_value);
			}
			if (node.m_device_id.has_value())
			{
				const DeviceId& id = *node.m_device_id;
				if (!container::with(devices, id))
				{
					report.m_errors.emplace_back("DEVICE_NOT_FOUND", "Unknown device", path + ".device_id", id.m_value);
				}
				if (!mapped.insert(id).second)
				{
					report.m_errors.emplace_back("BODY_DEVICE_MULTIPLE_NODES", "Device mounted twice", path + ".device_id", id.m_value);
				}
			}
		}
		for (const auto& id : devices)
		{
			if (!container::with(mapped, id))
			{
				report.m_errors.emplace_back("BODY_DEVICE_UNMAPPED", "Device needs a node", "$.nodes", id.m_value);
			}
		}
		if (!container::with(nodes, root))
		{
			report.m_errors.emplace_back("BODY_ROOT_NOT_FOUND", "Unknown root", "$.body.root_node", root.m_value);
		}
		index = 0;
		for (const auto& edge : cfg.m_mounts)
		{
			std::string path = "$.mounts[" + std::to_string(index++) + "]";
			for (const auto& id : { edge.m_child, edge.m_parent })
			{
				if (!container::with(nodes, id))
				{
					report.m_errors.emplace_back("BODY_NODE_NOT_FOUND", "Unknown mount endpoint", path, id.m_value);
				}
			}
			if (!parents.emplace(edge.m_child, edge.m_parent).second)
			{
				report.m_errors.emplace_back("BODY_MULTIPLE_PARENTS", "Multiple incoming edges", path + ".child", edge.m_child.m_value);
			}
			if (edge.m_transform.has_value())
			{
				double norm = 0;
				for (double x : edge.m_transform->m_rotation_xyzw)
				{
					norm += x * x;
				}
				bool finite = std::ranges::all_of(edge.m_transform->m_translation_m, [](double x)
				{
					return std::isfinite(x);
				});
				if (!finite || !std::isfinite(norm) || std::abs(std::sqrt(norm) - 1) > 1e-6)
				{
					report.m_errors.emplace_back("BODY_INVALID_TRANSFORM", "Expected finite position and unit quaternion", path + ".transform");
				}
			}
		}
		// Walk each parent chain once. A disconnected cycle cannot hide behind the root.
		for (const auto& id : nodes)
		{
			if (id != root && !container::with(parents, id))
			{
				report.m_errors.emplace_back("BODY_ORPHAN_NODE", "Non-root node has no parent", "$.mounts", id.m_value);
			}
			NodeId current = id;
			std::set<NodeId> chain;
			while (!container::with(visited, current) && container::with(parents, current))
			{
				if (!chain.insert(current).second)
				{
					report.m_errors.emplace_back("BODY_TOPOLOGY_CYCLE", "Cycle in mounting tree", "$.mounts", current.m_value);
					break;
				}
				current = parents.at(current);
			}
			visited.merge(chain);
		}
		if (container::with(parents, root))
		{
			report.m_errors.emplace_back("BODY_CONFIG_INVALID", "Root cannot have a parent", "$.mounts", root.m_value);
		}
		return report;
	}

	Result<Body> BodyLoader::loadFromConfig(BodyConfig&& cfg)
	{
		ValidationReport report = BodyValidator::validate(cfg);
		if (!report.valid())
		{
			return report.m_errors.front();
		}
		return Body(std::move(cfg));
	}
}

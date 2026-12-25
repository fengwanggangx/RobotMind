#include <robotmind/body/body.h>

namespace robotmind
{
	static Error missing(const NodeId& id)
	{
		return Error("BODY_NODE_NOT_FOUND", "Unknown node", "", id.m_value);
	}

	static Error missing(const DeviceId& id)
	{
		return Error("DEVICE_NOT_FOUND", "Unknown device", "", id.m_value);
	}

	Body::Body(BodyConfig&& cfg) : m_descriptor(std::move(cfg.m_body)), m_extensions(std::move(cfg.m_extensions))
	{
		m_topology.m_root = m_descriptor.m_root_node;
		for (auto& [device, required] : cfg.m_devices)
		{
			DeviceId id = device.m_id;
			if (required)
			{
				m_required.insert(id);
			}
			m_devices.try_emplace(id, std::move(device));
		}
		for (auto& node : cfg.m_nodes)
		{
			NodeId id = node.m_id;
			if (node.m_device_id.has_value())
			{
				m_topology.m_devices.emplace(*node.m_device_id, id);
			}
			m_topology.m_children.try_emplace(id);
			m_topology.m_nodes.emplace(id, std::move(node));
		}
		for (auto& edge : cfg.m_mounts)
		{
			NodeId child = edge.m_child;
			m_topology.m_mounts.emplace(child, std::move(edge));
		}
		// Child-key ordering gives deterministic sibling order.
		for (const auto& [child, edge] : m_topology.m_mounts)
		{
			m_topology.m_children.at(edge.m_parent).push_back(child);
		}
		m_state.m_device_count = m_devices.size();
	}

	Result<BodyNode> BodyTopology::getNode(const NodeId& id) const
	{
		const auto mIter = m_nodes.find(id);
		if (m_nodes.end() == mIter)
		{
			return missing(id);
		}
		return mIter->second;
	}

	Result<BodyNode> BodyTopology::getNodeByDevice(const DeviceId& id) const
	{
		NodeId node;
		if (!container::try_vfind(m_devices, id, node))
		{
			return missing(id);
		}
		return getNode(node);
	}

	Result<std::optional<MountRelation>> BodyTopology::getMountRelation(const NodeId& id) const
	{
		if (!hasNode(id))
		{
			return missing(id);
		}
		if (m_root == id)
		{
			return std::optional<MountRelation>{};
		}
		return std::optional<MountRelation>(m_mounts.at(id));
	}

	Result<std::optional<NodeId>> BodyTopology::getParent(const NodeId& id) const
	{
		if (!hasNode(id))
		{
			return missing(id);
		}
		if (m_root == id)
		{
			return std::optional<NodeId>{};
		}
		return std::optional<NodeId>(m_mounts.at(id).m_parent);
	}

	Result<std::vector<NodeId>> BodyTopology::getChildren(const NodeId& id) const
	{
		if (!hasNode(id))
		{
			return missing(id);
		}
		return m_children.at(id);
	}

	Result<std::vector<NodeId>> BodyTopology::getAncestors(const NodeId& id) const
	{
		if (!hasNode(id))
		{
			return missing(id);
		}
		std::vector<NodeId> out;
		NodeId current = id;
		while (m_root != current)
		{
			current = m_mounts.at(current).m_parent;
			out.push_back(current);
		}
		return out;
	}

	Result<std::vector<NodeId>> BodyTopology::getDescendants(const NodeId& id) const
	{
		if (!hasNode(id))
		{
			return missing(id);
		}
		std::vector<NodeId> out, stack{ id };
		while (!stack.empty())
		{
			NodeId current = std::move(stack.back());
			stack.pop_back();
			const std::vector<NodeId>& children = m_children.at(current);
			stack.insert(stack.end(), children.rbegin(), children.rend());
			if (id != current)
			{
				out.push_back(std::move(current));
			}
		}
		return out;
	}

	std::vector<BodyNode> BodyTopology::getAllNodes() const
	{
		std::vector<BodyNode> out;
		out.reserve(m_nodes.size());
		out.push_back(getRoot());
		for (const auto& id : getDescendants(m_root).value())
		{
			out.push_back(m_nodes.at(id));
		}
		return out;
	}

	Result<size_t> BodyTopology::getDepth(const NodeId& id) const
	{
		if (!hasNode(id))
		{
			return missing(id);
		}
		return getAncestors(id).value().size();
	}

	Result<bool> BodyTopology::isAncestor(const NodeId& parent, const NodeId& child) const
	{
		if (!hasNode(parent))
		{
			return missing(parent);
		}
		if (!hasNode(child))
		{
			return missing(child);
		}
		return container::with(getAncestors(child).value(), parent);
	}

	Result<std::vector<NodeId>> BodyTopology::getPath(const NodeId& from, const NodeId& to) const
	{
		if (!hasNode(from))
		{
			return missing(from);
		}
		if (!hasNode(to))
		{
			return missing(to);
		}
		std::vector<NodeId> left = getAncestors(from).value(), right = getAncestors(to).value();
		left.insert(left.begin(), from);
		right.insert(right.begin(), to);
		while (left.size() > 1 && right.size() > 1 && left[left.size() - 2] == right[right.size() - 2])
		{
			left.pop_back();
			right.pop_back();
		}
		right.pop_back();
		left.insert(left.end(), right.rbegin(), right.rend());
		return left;
	}

	Result<Device> Body::getDevice(const DeviceId& id) const
	{
		const auto mIter = m_devices.find(id);
		if (m_devices.end() == mIter)
		{
			return missing(id);
		}
		return mIter->second;
	}

	Result<bool> Body::isDeviceReady(const DeviceId& id) const
	{
		if (!hasDevice(id))
		{
			return missing(id);
		}
		return m_devices.at(id).isReady();
	}

	Result<std::vector<NodeId>> Body::getDevicePath(const DeviceId& id) const
	{
		if (!hasDevice(id))
		{
			return missing(id);
		}
		return m_topology.getPath(m_descriptor.m_root_node, m_topology.m_devices.at(id));
	}

	Result<std::vector<Device>> Body::getDevicesUnder(const NodeId& id) const
	{
		if (!m_topology.hasNode(id))
		{
			return missing(id);
		}
		std::vector<NodeId> nodes = m_topology.getDescendants(id).value();
		nodes.insert(nodes.begin(), id);
		std::vector<Device> result;
		for (const auto& node : nodes)
		{
			const std::optional<DeviceId>& device = m_topology.m_nodes.at(node).m_device_id;
			if (device.has_value())
			{
				result.push_back(m_devices.at(*device));
			}
		}
		return result;
	}

	std::vector<Device> Body::getDevices() const
	{
		return select([](const Device&)
		{
			return true;
		});
	}

	std::vector<Device> Body::getFaultDevices() const
	{
		return select([](const Device& device)
		{
			return Health::Fault == device.getHealth();
		});
	}

	std::vector<Device> Body::getRequiredDevices() const
	{
		return select([this](const Device& device)
		{
			return container::with(m_required, device.getId());
		});
	}

	std::vector<Device> Body::findDevicesByHealth(Health t) const
	{
		return select([&](const Device& device)
		{
			return t == device.getHealth();
		});
	}

	std::vector<Device> Body::findDevicesByCategory(DeviceCategory t) const
	{
		return select([&](const Device& device)
		{
			return t == device.getCategory();
		});
	}

	std::vector<Device> Body::findDevicesByType(const std::string& type) const
	{
		return select([&](const Device& device)
		{
			return type == device.getType();
		});
	}

	std::vector<Device> Body::findDevicesByTag(const std::string& tag) const
	{
		return select([&](const Device& device)
		{
			return device.hasTag(tag);
		});
	}
}

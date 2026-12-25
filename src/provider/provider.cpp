#include <robotmind/provider/provider.h>

namespace robotmind
{
	ValidationReport IProvider::validateBinding(const ProviderBinding& binding, const Body& body, const _TyServices& services) const
	{
		ValidationReport report;
		const ProviderDescriptor& desc = describe();
		auto fail = [&](const std::string& code, const std::string& role, const std::string& msg)
		{
			report.m_errors.emplace_back(code, msg, binding.m_id + "." + role, binding.m_id);
		};
		std::map<DeviceId, std::string> used;
		std::map<std::string, NodeId> nodes;
		for (const auto& [role, spec] : desc.m_devices)
		{
			const auto mIter = binding.m_devices.find(role);
			if (binding.m_devices.end() == mIter)
			{
				fail("BINDING_ROLE_MISSING", role, "Missing device role");
				continue;
			}
			const DeviceId& id = mIter->second;
			Result<Device> result = body.getDevice(id);
			if (!result.ok())
			{
				fail("BINDING_DEVICE_UNKNOWN", role, id.m_value);
				continue;
			}
			const Device& device = result.value();
			if (!container::with(spec.m_types, device.getType()))
			{
				fail("BINDING_TYPE_MISMATCH", role, device.getType());
			}
			for (const auto& key : spec.m_properties)
			{
				if (!device.hasProperty(key))
				{
					fail("BINDING_PROPERTY_MISSING", role, key);
				}
			}
			const auto previous = used.find(id);
			if (used.end() != previous && (!spec.m_allow_shared || !desc.m_devices.at(previous->second).m_allow_shared))
			{
				fail("BINDING_DEVICE_REUSED", role, id.m_value);
			}
			used.emplace(id, role);
			nodes.emplace(role, body.getDeviceNode(id).value().m_id);
		}
		for (const auto& [role, id] : binding.m_devices)
		{
			if (!container::with(desc.m_devices, role) || container::with(desc.m_services, role))
			{
				fail("BINDING_ROLE_UNKNOWN", role, id.m_value);
			}
		}
		for (const auto& [parent, child] : desc.m_ancestors)
		{
			if (!container::with(nodes, parent) || !container::with(nodes, child))
			{
				fail("BINDING_ROLE_MISSING", parent, child);
				continue;
			}
			const NodeId& a = nodes.at(parent);
			const NodeId& b = nodes.at(child);
			if (!body.getTopology().isAncestor(a, b).value())
			{
				std::string path;
				for (const auto& id : body.getTopology().getPath(a, b).value())
				{
					path += "/" + id.m_value;
				}
				fail("BINDING_TOPOLOGY_MISMATCH", child, path);
			}
		}
		for (const auto& [role, contract] : desc.m_services)
		{
			const auto mIter = binding.m_services.find(role);
			if (binding.m_services.end() == mIter || !container::with(services, mIter->second) || !services.at(mIter->second).m_contract.supports(contract))
			{
				fail("BINDING_SERVICE_MISSING", role, contract.m_name);
			}
		}
		for (const auto& [role, id] : binding.m_services)
		{
			if (!container::with(desc.m_services, role))
			{
				fail("BINDING_ROLE_UNKNOWN", role, id);
			}
		}
		return report;
	}
}

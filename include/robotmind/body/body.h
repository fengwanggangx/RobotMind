#pragma once
#include <array>
#include <filesystem>
#include <robotmind/device/device.h>
#include <set>

namespace robotmind
{
	struct Transform
	{
		std::array<double, 3> m_translation_m{};
		std::array<double, 4> m_rotation_xyzw{};
	};

	struct MountRelation
	{
		NodeId m_parent, m_child;
		bool m_movable{ false }, m_detachable{ false };
		std::optional<Transform> m_transform;
	};

	struct BodyNode
	{
		NodeId m_id;
		std::string m_name;
		std::optional<DeviceId> m_device_id;
		PropertySet m_properties, m_metadata;
	};

	struct BodyDescriptor : Descriptor
	{
		BodyId m_id;
		NodeId m_root_node;
	};

	struct BodyConfig
	{
		BodyDescriptor m_body;
		std::vector<std::pair<DeviceDescriptor, bool>> m_devices;
		std::vector<BodyNode> m_nodes;
		std::vector<MountRelation> m_mounts;
		PropertySet m_extensions;
	};

	struct ValidationReport
	{
		std::vector<Error> m_errors, m_warnings;

		bool valid() const
		{
			return m_errors.empty();
		}
	};

	class BodyValidator
	{
	public:
		static ValidationReport validate(const BodyConfig& cfg);
	};

	class BodyTopology
	{
		friend class Body;
		NodeId m_root;
		std::map<NodeId, BodyNode> m_nodes;
		std::map<NodeId, MountRelation> m_mounts;
		std::map<DeviceId, NodeId> m_devices;
		std::map<NodeId, std::vector<NodeId>> m_children;

	public:
		const BodyNode& getRoot() const
		{
			return m_nodes.at(m_root);
		}

		bool hasNode(const NodeId& id) const
		{
			return container::with(m_nodes, id);
		}

		std::vector<BodyNode> getAllNodes() const;
		Result<BodyNode> getNode(const NodeId& id) const;
		Result<BodyNode> getNodeByDevice(const DeviceId& id) const;
		Result<size_t> getDepth(const NodeId& id) const;
		Result<std::optional<NodeId>> getParent(const NodeId& id) const;
		Result<std::vector<NodeId>> getChildren(const NodeId& id) const;
		Result<std::vector<NodeId>> getAncestors(const NodeId& id) const;
		Result<std::vector<NodeId>> getDescendants(const NodeId& id) const;
		Result<std::vector<NodeId>> getPath(const NodeId& from, const NodeId& to) const;
		Result<bool> isAncestor(const NodeId& parent, const NodeId& child) const;
		Result<std::optional<MountRelation>> getMountRelation(const NodeId& id) const;
	};

	enum class BodyLifecycle
	{
		Loaded,
		Initializing,
		Active,
		Deactivating,
		Inactive
	};

	struct BodyState
	{
		BodyLifecycle m_lifecycle{ BodyLifecycle::Loaded };
		Health m_health{ Health::Unknown };
		uint64_t m_epoch{ 0 }, m_revision{ 0 };
		size_t m_device_count{ 0 }, m_ready_count{ 0 }, m_fault_count{ 0 }, m_offline_count{ 0 };
		std::optional<uint64_t> m_last_update;
		std::vector<Diagnostic> m_diagnostics;
	};

	class Body
	{
		friend class BodyLoader;
		friend class BodyManager;
		BodyDescriptor m_descriptor;
		BodyTopology m_topology;
		BodyState m_state;
		std::map<DeviceId, Device> m_devices;
		std::set<DeviceId> m_required;
		PropertySet m_extensions;
		explicit Body(BodyConfig&& cfg);
		void summarize();

		template <class P>
		std::vector<Device> select(P match) const
		{
			std::vector<Device> result;
			for (const auto& v : m_devices)
			{
				if (match(v.second))
				{
					result.push_back(v.second);
				}
			}
			return result;
		}

	public:
		const BodyId& getId() const
		{
			return m_descriptor.m_id;
		}

		const std::string& getName() const
		{
			return m_descriptor.m_name;
		}

		const std::string& getRevision() const
		{
			return m_descriptor.m_revision;
		}

		const BodyDescriptor& getDescriptor() const
		{
			return m_descriptor;
		}

		const std::optional<std::string>& getModel() const
		{
			return m_descriptor.m_model;
		}

		const PropertySet& getExtensions() const
		{
			return m_extensions;
		}

		uint64_t getEpoch() const
		{
			return m_state.m_epoch;
		}

		const BodyState& getState() const
		{
			return m_state;
		}

		Body getSnapshot() const
		{
			return *this;
		}

		bool isActive() const
		{
			return BodyLifecycle::Active == m_state.m_lifecycle;
		}

		bool isHealthy() const
		{
			return Health::Healthy == m_state.m_health;
		}

		bool hasFault() const
		{
			return 0 != m_state.m_fault_count;
		}

		bool hasRequiredDeviceFault() const;
		Result<bool> isDeviceReady(const DeviceId& id) const;

		size_t getDeviceCount() const
		{
			return m_devices.size();
		}

		bool hasDevice(const DeviceId& id) const
		{
			return container::with(m_devices, id);
		}

		Result<Device> getDevice(const DeviceId& id) const;
		std::vector<Device> getDevices() const;
		std::vector<Device> getFaultDevices() const;
		std::vector<Device> getRequiredDevices() const;
		std::vector<Device> findDevicesByHealth(Health t) const;
		std::vector<Device> findDevicesByCategory(DeviceCategory t) const;
		std::vector<Device> findDevicesByTag(const std::string& tag) const;
		std::vector<Device> findDevicesByType(const std::string& type) const;

		const BodyTopology& getTopology() const
		{
			return m_topology;
		}

		const BodyNode& getRootNode() const
		{
			return m_topology.getRoot();
		}

		Result<BodyNode> getDeviceNode(const DeviceId& id) const
		{
			return m_topology.getNodeByDevice(id);
		}

		Result<std::vector<Device>> getDevicesUnder(const NodeId& id) const;
		Result<std::vector<NodeId>> getDevicePath(const DeviceId& id) const;
	};

	class BodyLoader
	{
	public:
		static Result<Body> loadFromConfig(BodyConfig&& cfg);
		static Result<Body> loadFromString(const std::string& json);
		static Result<Body> loadFromFile(const std::filesystem::path& path);
		static ValidationReport validateFile(const std::filesystem::path& path);

		static std::vector<std::string> getSupportedSchemaVersions()
		{
			return { "1.0" };
		}
	};
}

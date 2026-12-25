#pragma once
#include <robotmind/core/types.h>

namespace robotmind
{
	enum class DeviceLifecycle
	{
		Created,
		Offline,
		Initializing,
		Ready,
		Disabled,
		ShuttingDown
	};
	enum class Health
	{
		Unknown,
		Healthy,
		Warning,
		Degraded,
		Fault
	};
	enum class Activity
	{
		Unknown,
		Idle,
		Busy,
		Stopping
	};
	enum class DeviceCategory
	{
		Sensor,
		Actuator,
		Controller,
		Computing,
		Power,
		Communication,
		Interface,
		Mechanism,
		Other
	};

	struct Descriptor
	{
		std::string m_name, m_description, m_revision;
		std::optional<std::string> m_model;
		std::vector<std::string> m_tags;
		PropertySet m_properties, m_limits, m_metadata;
	};

	struct DeviceDescriptor : Descriptor
	{
		DeviceId m_id;
		DeviceCategory m_category{ DeviceCategory::Other };
		std::string m_type, m_manufacturer, m_serial_number;
	};

	struct Diagnostic
	{
		std::string m_id, m_severity, m_source, m_code, m_message;
		uint64_t m_sample_time{ 0 };
	};

	struct DeviceState
	{
		DeviceLifecycle m_lifecycle{ DeviceLifecycle::Created };
		Health m_health{ Health::Unknown };
		Activity m_activity{ Activity::Unknown };
		PropertySet m_telemetry;
		std::vector<Diagnostic> m_diagnostics;
		std::optional<uint64_t> m_last_update, m_last_heartbeat;
		uint64_t m_revision{ 0 };
		bool m_disconnected{ false };
	};

	struct DeviceRef
	{
		BodyId m_body_id;
		uint64_t m_epoch{ 0 };
		DeviceId m_device_id;
	};

	struct StateUpdate
	{
		DeviceRef m_ref;
		std::string m_source;
		uint64_t m_seq{ 0 }, m_sample_time{ 0 };
		std::optional<DeviceLifecycle> m_lifecycle;
		std::optional<Health> m_health;
		std::optional<Activity> m_activity;
		std::optional<PropertySet> m_telemetry;
		std::optional<Diagnostic> m_diagnostic;
		std::optional<std::string> m_clear_diagnostic;
		bool m_heartbeat{ false };
	};

	class Device
	{
		friend class BodyManager;
		DeviceDescriptor m_descriptor;
		DeviceState m_state;
		std::map<std::string, uint64_t> m_sequences;

	public:
		explicit Device(DeviceDescriptor&& info) : m_descriptor(std::move(info))
		{
		}

		const DeviceId& getId() const
		{
			return m_descriptor.m_id;
		}

		const std::string& getName() const
		{
			return m_descriptor.m_name;
		}

		const std::string& getType() const
		{
			return m_descriptor.m_type;
		}

		DeviceCategory getCategory() const
		{
			return m_descriptor.m_category;
		}

		const DeviceDescriptor& getDescriptor() const
		{
			return m_descriptor;
		}

		const std::vector<std::string>& getTags() const
		{
			return m_descriptor.m_tags;
		}

		bool hasTag(const std::string& tag) const
		{
			return container::with(getTags(), tag);
		}

		const PropertySet& getLimits() const
		{
			return m_descriptor.m_limits;
		}

		const PropertySet& getProperties() const
		{
			return m_descriptor.m_properties;
		}

		bool hasProperty(const std::string& key) const
		{
			return getProperties().has(key);
		}

		Result<PropertyValue> getLimit(const std::string& key) const
		{
			return getLimits().get(key);
		}

		Result<PropertyValue> getProperty(const std::string& key) const
		{
			return getProperties().get(key);
		}

		Health getHealth() const
		{
			return m_state.m_health;
		}

		Activity getActivity() const
		{
			return m_state.m_activity;
		}

		const DeviceState& getState() const
		{
			return m_state;
		}

		DeviceLifecycle getLifecycle() const
		{
			return m_state.m_lifecycle;
		}

		const std::vector<Diagnostic>& getDiagnostics() const
		{
			return m_state.m_diagnostics;
		}

		bool isBusy() const
		{
			return Activity::Busy == getActivity();
		}

		bool isHealthy() const
		{
			return Health::Healthy == getHealth();
		}

		bool isReady() const
		{
			return DeviceLifecycle::Ready == getLifecycle();
		}

		Result<PropertyValue> getTelemetry(const std::string& key) const
		{
			if (!isReady())
			{
				return Error("DEVICE_STALE_UPDATE", "Device is not ready", key);
			}
			return m_state.m_telemetry.get(key);
		}
	};
}

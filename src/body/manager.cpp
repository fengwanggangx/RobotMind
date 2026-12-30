#include <robotmind/body/manager.h>

namespace robotmind
{
	bool Body::hasRequiredDeviceFault() const
	{
		for (const auto& id : m_required)
		{
			const DeviceState& state = m_devices.at(id).getState();
			if (Health::Fault == state.m_health || state.m_disconnected || DeviceLifecycle::Disabled == state.m_lifecycle)
			{
				return true;
			}
		}
		return false;
	}

	void Body::summarize()
	{
		m_state.m_ready_count = m_state.m_fault_count = m_state.m_offline_count = 0;
		m_state.m_diagnostics.clear();
		bool unknown = false, degraded = false;
		for (const auto& [id, device] : m_devices)
		{
			const DeviceState& state = device.getState();
			m_state.m_ready_count += device.isReady();
			m_state.m_fault_count += Health::Fault == state.m_health;
			m_state.m_offline_count += DeviceLifecycle::Offline == state.m_lifecycle;
			m_state.m_diagnostics.insert(m_state.m_diagnostics.end(), state.m_diagnostics.begin(), state.m_diagnostics.end());
			if (container::with(m_required, id) && (!device.isReady() || Health::Unknown == state.m_health))
			{
				unknown = true;
			}
			degraded = degraded || !device.isReady() || !device.isHealthy();
		}
		m_state.m_health = hasRequiredDeviceFault() ? Health::Fault : unknown ? Health::Unknown
		                                                          : degraded  ? Health::Degraded
		                                                                      : Health::Healthy;
	}

	Result<BodyId> BodyManager::registerBody(Body&& body)
	{
		BodyId id = body.getId();
		if (BodyLifecycle::Loaded != body.getState().m_lifecycle)
		{
			return Error("BODY_CONFIG_INVALID", "Register only loaded bodies");
		}
		if (!m_bodies.try_emplace(id, std::move(body)).second)
		{
			return Error("BODY_DUPLICATE_ID", "Body already registered", "", id.m_value);
		}
		return id;
	}

	Result<BodyId> BodyManager::loadBody(const std::filesystem::path& path)
	{
		Result<Body> loaded = BodyLoader::loadFromFile(path);
		if (!loaded.ok())
		{
			return loaded.error();
		}
		return registerBody(std::move(loaded).value());
	}

	Result<Body> BodyManager::getBody(const BodyId& id) const
	{
		const auto mIter = m_bodies.find(id);
		if (m_bodies.end() == mIter)
		{
			return Error("BODY_NOT_FOUND", "Unknown body", "", id.m_value);
		}
		return mIter->second;
	}

	std::vector<Body> BodyManager::getBodies() const
	{
		std::vector<Body> out;
		out.reserve(m_bodies.size());
		for (const auto& item : m_bodies)
		{
			out.push_back(item.second);
		}
		return out;
	}

	Result<Body> BodyManager::getActiveBody() const
	{
		if (!hasActiveBody())
		{
			return Error("BODY_NOT_ACTIVE", "No active body");
		}
		return getBody(*m_active);
	}

	Result<Unit> BodyManager::unloadBody(const BodyId& id)
	{
		if (m_active == id)
		{
			return Error("BODY_BUSY", "Deactivate body first");
		}
		if (0 == m_bodies.erase(id))
		{
			return Error("BODY_NOT_FOUND", "Unknown body");
		}
		return Unit{};
	}

	Result<Unit> BodyManager::checkIdle() const
	{
		if (hasActiveBody())
		{
			for (const auto& [id, device] : m_bodies.at(*m_active).m_devices)
			{
				if (Activity::Idle != device.getActivity())
				{
					return Error("BODY_BUSY", "Idle confirmation required", "", id.m_value);
				}
			}
		}
		return Unit{};
	}

	Result<Unit> BodyManager::deactivateBody()
	{
		if (!hasActiveBody())
		{
			return Error("BODY_NOT_ACTIVE", "No active body");
		}
		Result<Unit> idle = checkIdle();
		if (!idle.ok())
		{
			return idle.error();
		}
		Body& body = m_bodies.at(*m_active);
		body.m_state.m_lifecycle = BodyLifecycle::Inactive;
		++body.m_state.m_revision;
		m_active.reset();
		return Unit{};
	}

	Result<Body> BodyManager::activateBody(const BodyId& id)
	{
		if (hasActiveBody() && m_active != id)
		{
			return Error("BODY_BUSY", "Use switchBody");
		}
		return switchBody(id);
	}

	static Result<DeviceState> advance(const DeviceState& old, const StateUpdate& update);

	Result<Body> BodyManager::switchBody(const BodyId& id)
	{
		if (m_active == id)
		{
			return getActiveBody();
		}
		Result<Body> candidate = getBody(id);
		if (!candidate.ok())
		{
			return candidate.error();
		}
		Result<Unit> idle = checkIdle();
		if (!idle.ok())
		{
			return idle.error();
		}
		Body& next = m_bodies.at(id);
		Body prepared = std::move(candidate).value();
		prepared.m_state = BodyState{};
		prepared.m_state.m_lifecycle = BodyLifecycle::Initializing;
		prepared.m_state.m_device_count = prepared.m_devices.size();
		prepared.m_state.m_epoch = m_epoch + 1;
		prepared.m_state.m_revision = 1;
		prepared.m_state.m_last_update = 0;
		// Only the simulator can supply this initial self-test result.
		for (auto& [key, device] : prepared.m_devices)
		{
			device.m_sequences.clear();
			DeviceState& state = device.m_state;
			state = DeviceState{};
			for (DeviceLifecycle phase : { DeviceLifecycle::Offline, DeviceLifecycle::Initializing, DeviceLifecycle::Ready })
			{
				StateUpdate update;
				update.m_lifecycle = phase;
				if (DeviceLifecycle::Ready == phase)
				{
					update.m_health = Health::Healthy;
					update.m_activity = Activity::Idle;
				}
				Result<DeviceState> result = advance(state, update);
				if (!result.ok())
				{
					return Error("BODY_ACTIVATION_FAILED", result.error().m_message, "", key.m_value);
				}
				state = std::move(result).value();
			}
			state.m_revision = 1;
			state.m_last_update = 0;
		}
		prepared.summarize();
		prepared.m_state.m_lifecycle = BodyLifecycle::Active;
		BodyId nextId = id;
		if (hasActiveBody())
		{
			BodyState& previous = m_bodies.at(*m_active).m_state;
			previous.m_lifecycle = BodyLifecycle::Inactive;
			++previous.m_revision;
		}
		next = std::move(prepared);
		m_active = std::move(nextId);
		++m_epoch;
		return next;
	}

	static bool canTransition(DeviceLifecycle from, DeviceLifecycle to)
	{
		if (from == to)
		{
			return true;
		}
		switch (from)
		{
		case DeviceLifecycle::Offline:
			return DeviceLifecycle::Initializing == to || DeviceLifecycle::Disabled == to;
		case DeviceLifecycle::Initializing:
			return DeviceLifecycle::Ready == to || DeviceLifecycle::Offline == to;
		case DeviceLifecycle::Ready:
			return DeviceLifecycle::ShuttingDown == to || DeviceLifecycle::Offline == to;
		default:
			return DeviceLifecycle::Offline == to;
		}
	}

	static bool canChangeActivity(Activity from, Activity to)
	{
		if (from == to || Activity::Unknown == to || Activity::Idle == to)
		{
			return true;
		}
		return (Activity::Idle == from && Activity::Busy == to) || (Activity::Busy == from && Activity::Stopping == to);
	}

	static Result<DeviceState> advance(const DeviceState& old, const StateUpdate& update)
	{
		DeviceState next = old;
		next.m_lifecycle = update.m_lifecycle.value_or(old.m_lifecycle);
		next.m_activity = update.m_activity.value_or(old.m_activity);
		next.m_health = update.m_health.value_or(old.m_health);
		if (!canTransition(old.m_lifecycle, next.m_lifecycle) || !canChangeActivity(old.m_activity, next.m_activity))
		{
			return Error("DEVICE_INVALID_STATE_TRANSITION", "Invalid lifecycle or activity change");
		}
		if (Activity::Busy == next.m_activity && Activity::Busy != old.m_activity && Health::Healthy != next.m_health)
		{
			return Error("DEVICE_INVALID_STATE_TRANSITION", "A new operation requires a healthy device");
		}
		if (DeviceLifecycle::Ready != next.m_lifecycle)
		{
			if (update.m_telemetry.has_value() || (update.m_activity.has_value() && Activity::Unknown != next.m_activity))
			{
				return Error("DEVICE_INVALID_STATE_TRANSITION", "Non-ready device cannot report active data");
			}
			next.m_activity = Activity::Unknown;
			next.m_telemetry = PropertySet{};
			if (DeviceLifecycle::Offline == next.m_lifecycle && DeviceLifecycle::Ready == old.m_lifecycle)
			{
				next.m_disconnected = true;
			}
			if (Health::Fault != next.m_health)
			{
				next.m_health = Health::Unknown;
			}
		}
		else if (DeviceLifecycle::Ready != old.m_lifecycle)
		{
			if (!update.m_health.has_value() || Health::Unknown == next.m_health)
			{
				return Error("DEVICE_INVALID_STATE_TRANSITION", "Fresh self-test required");
			}
			next.m_disconnected = false;
		}
		return next;
	}

	Result<Unit> BodyManager::applyStateUpdate(const StateUpdate& update)
	{
		const DeviceRef& ref = update.m_ref;
		if (!hasActiveBody())
		{
			return Error("BODY_NOT_ACTIVE", "No active body");
		}
		if (m_active != ref.m_body_id || m_epoch != ref.m_epoch)
		{
			return Error("BODY_STALE_EPOCH", "Update refers to another activation");
		}
		Body& body = m_bodies.at(*m_active);
		const auto mIter = body.m_devices.find(ref.m_device_id);
		if (body.m_devices.end() == mIter)
		{
			return Error("DEVICE_NOT_FOUND", "Unknown device", "", ref.m_device_id.m_value);
		}
		Device& device = mIter->second;
		const DeviceState& old = device.getState();
		uint64_t seq = 0;
		if (!container::with(m_allowed_sources, update.m_source) || (container::try_vfind(device.m_sequences, update.m_source, seq) && update.m_seq <= seq) || update.m_sample_time < old.m_last_update.value_or(0))
		{
			return Error("DEVICE_STALE_UPDATE", "Invalid source, sequence or sample time");
		}
		Result<DeviceState> transition = advance(old, update);
		if (!transition.ok())
		{
			return transition.error();
		}
		DeviceState next = std::move(transition).value();
		if (update.m_heartbeat)
		{
			next.m_last_heartbeat = update.m_sample_time;
		}
		if (update.m_telemetry.has_value())
		{
			next.m_telemetry = *update.m_telemetry;
		}
		if (update.m_diagnostic.has_value() || update.m_clear_diagnostic.has_value())
		{
			container::remove_at(next.m_diagnostics, [&update](const Diagnostic& info)
			{
				return update.m_source == info.m_source && (update.m_clear_diagnostic == info.m_id || (update.m_diagnostic.has_value() && update.m_diagnostic->m_id == info.m_id));
			});
			if (update.m_diagnostic.has_value())
			{
				Diagnostic& info = next.m_diagnostics.emplace_back(*update.m_diagnostic);
				info.m_source = update.m_source;
				info.m_sample_time = update.m_sample_time;
			}
		}
		next.m_last_update = update.m_sample_time;
		++next.m_revision;
		device.m_sequences[update.m_source] = update.m_seq;
		device.m_state = std::move(next);
		++body.m_state.m_revision;
		body.m_state.m_last_update = std::max(body.m_state.m_last_update.value_or(0), update.m_sample_time);
		body.summarize();
		return Unit{};
	}
}

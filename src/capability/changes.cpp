#include <robotmind/capability/runtime.h>

namespace robotmind
{
	namespace
	{
		bool sameReasons(const Assessment& a, const Assessment& b)
		{
			return std::ranges::equal(a.m_reasons, b.m_reasons, [](const Reason& left, const Reason& right)
			{
				return std::tie(left.m_status, left.m_role, left.m_id, left.m_code) == std::tie(right.m_status, right.m_role, right.m_id, right.m_code);
			});
		}

		bool matchesFilter(const ChangeFilter& filter, const RegistryChange& change, const RegistrySnapshot& view)
		{
			if (!change.m_key.has_value())
			{
				return true;
			}
			if (!filter.m_kinds.empty() && !container::with(filter.m_kinds, change.m_kind))
			{
				return false;
			}
			if (ChangeKind::EvidenceRefreshed == change.m_kind && !filter.m_evidence)
			{
				return false;
			}
			const InstanceKey& key = *change.m_key;
			const CapabilityInstance& instance = view.entries().at(key).m_instance;
			if (!filter.m_operation.empty() && filter.m_operation != instance.getDefinitionKey().m_name)
			{
				return false;
			}
			if (!filter.m_provider.empty() && filter.m_provider != key.m_provider_id)
			{
				return false;
			}
			return filter.m_device.empty() || container::with(view.index().dependents(SourceKey::device(DeviceId{ filter.m_device })), key);
		}

		std::vector<RegistryChange> differences(const RegistrySnapshot& before, const RegistrySnapshot& after)
		{
			std::vector<RegistryChange> changes;
			bool switched = before.scope() != after.scope();
			if (switched)
			{
				changes.push_back({ ChangeKind::ScopeChanged, {}, {}, {} });
			}
			for (const auto& [key, item] : before.entries())
			{
				if (switched || !container::with(after.entries(), key))
				{
					changes.push_back({ ChangeKind::Removed, key, item.m_assessment.m_status, {} });
				}
			}
			for (const auto& [key, item] : after.entries())
			{
				const auto previous = before.entries().find(key);
				Availability status = item.m_assessment.m_status;
				if (switched || before.entries().end() == previous)
				{
					changes.push_back({ ChangeKind::Added, key, {}, status });
					continue;
				}
				if (previous->second.m_token == item.m_token)
				{
					continue;
				}
				const Assessment& old = previous->second.m_assessment;
				ChangeKind kind = old.m_status != status ? ChangeKind::AvailabilityChanged : !sameReasons(old, item.m_assessment) ? ChangeKind::ReasonsChanged
				                                                                                                                  : ChangeKind::EvidenceRefreshed;
				changes.push_back({ kind, key, old.m_status, status });
			}
			if (RegistryMode::Invalid == after.mode() || RegistryMode::Pending == after.mode())
			{
				changes.push_back({ ChangeKind::RegistryInvalidated, {}, {}, {} });
			}
			std::ranges::stable_sort(changes, {}, &RegistryChange::m_kind);
			return changes;
		}
	}

	Subscription ChangePublisher::subscribe(const _TySnapshot& baseline, const ChangeFilter& filter, _TyObserver&& observer)
	{
		uint64_t token = ++m_next;
		m_listeners.emplace(token, std::make_shared<Listener>(Listener{ filter, std::move(observer) }));
		return { token, baseline };
	}

	void ChangePublisher::unsubscribe(uint64_t token)
	{
		m_listeners.erase(token);
	}

	size_t ChangePublisher::publish(const _TySnapshot& before, const _TySnapshot& after)
	{
		if (m_listeners.empty())
		{
			return 0;
		}
		std::vector<RegistryChange> changes = differences(*before, *after);
		// Keep callbacks alive across self-unsubscription. New subscribers start at the next batch.
		const std::map<uint64_t, std::shared_ptr<Listener>>& listeners = m_listeners;
		std::vector<uint64_t> tokens;
		for (const auto& [token, listener] : listeners)
		{
			tokens.push_back(token);
		}
		size_t errors = 0;
		for (uint64_t token : tokens)
		{
			const auto mIter = m_listeners.find(token);
			if (m_listeners.end() == mIter)
			{
				continue;
			}
			std::shared_ptr<Listener> listener = mIter->second;
			ChangeBatch batch{ before, after, 0, {} };
			if (listener->m_resync)
			{
				batch.m_changes.push_back({ ChangeKind::ResyncRequired, {}, {}, {} });
			}
			for (const auto& change : changes)
			{
				if (matchesFilter(listener->m_filter, change, ChangeKind::Removed == change.m_kind ? *before : *after))
				{
					batch.m_changes.push_back(change);
				}
			}
			if (batch.m_changes.empty())
			{
				continue;
			}
			batch.m_delivery_sequence = ++listener->m_sequence;
			try
			{
				listener->m_observer(batch);
				listener->m_resync = false;
			}
			catch (...)
			{
				listener->m_resync = true;
				++errors;
			}
		}
		return errors;
	}
}

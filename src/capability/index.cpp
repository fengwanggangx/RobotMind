#include <robotmind/capability/registry.h>

namespace robotmind
{
	SourceKey SourceKey::device(const DeviceId& id)
	{
		return { SourceKind::Device, id.m_value, 0, {} };
	}

	SourceKey SourceKey::provider(const std::string& id, uint64_t generation)
	{
		return { SourceKind::Provider, id, generation, {} };
	}

	SourceKey SourceKey::service(const std::string& id, std::optional<DefinitionKey> contract)
	{
		return { SourceKind::Service, id, 0, std::move(contract) };
	}

	namespace
	{
		SourceKey logical(const SourceKey& source)
		{
			return { source.m_kind, source.m_id, 0, {} };
		}
	}

	// Bidirectional membership and empty-bucket cleanup adapted from XEngine CSubscriptionMgr.
	Result<Unit> DependencyIndex::attach(const CapabilityInstance& instance)
	{
		const InstanceKey& key = instance.getKey();
		if (container::with(m_forward, key))
		{
			return Error("REGISTRY_DUPLICATE_INSTANCE", "Duplicate instance", key.m_export_id);
		}
		_TyDependencies deps;
		deps[SourceKey::provider(key.m_provider_id, key.m_generation)].insert("provider");
		for (const auto& [role, binding] : instance.getDeviceRefs())
		{
			const DeviceRef& ref = binding.m_ref;
			if (ref.m_body_id != key.m_body_id || ref.m_epoch != key.m_epoch)
			{
				return Error("REGISTRY_SCOPE_MISMATCH", "Invalid device binding", role);
			}
			deps[SourceKey::device(ref.m_device_id)].insert(role);
		}
		for (const auto& [role, binding] : instance.getServiceRefs())
		{
			deps[SourceKey::service(binding.first, binding.second)].insert(role);
		}
		for (const auto& [source, roles] : deps)
		{
			m_reverse[source].insert(key);
			if (SourceKind::Device != source.m_kind)
			{
				m_reverse[logical(source)].insert(key);
			}
		}
		m_forward.emplace(key, std::move(deps));
		return Unit{};
	}

	void DependencyIndex::detach(const InstanceKey& key)
	{
		const auto mIter = m_forward.find(key);
		if (m_forward.end() == mIter)
		{
			return;
		}
		for (const auto& [source, roles] : mIter->second)
		{
			for (const auto& bucket : { source, logical(source) })
			{
				const auto reverse = m_reverse.find(bucket);
				if (m_reverse.end() != reverse)
				{
					reverse->second.erase(key);
					if (reverse->second.empty())
					{
						m_reverse.erase(reverse);
					}
				}
			}
		}
		m_forward.erase(mIter);
	}

	const _TyDependencies& DependencyIndex::dependencies(const InstanceKey& key) const
	{
		static const _TyDependencies empty;
		const auto mIter = m_forward.find(key);
		return m_forward.end() == mIter ? empty : mIter->second;
	}

	const _TyKeys& DependencyIndex::dependents(const SourceKey& source) const
	{
		static const _TyKeys empty;
		const auto mIter = m_reverse.find(source);
		return m_reverse.end() == mIter ? empty : mIter->second;
	}

	bool DependencyIndex::verify(const _TyEntries& entries) const
	{
		DependencyIndex rebuilt;
		for (const auto& [key, entry] : entries)
		{
			if (key != entry.m_instance.getKey() || !rebuilt.attach(entry.m_instance).ok())
			{
				return false;
			}
		}
		return rebuilt.m_forward == m_forward && rebuilt.m_reverse == m_reverse;
	}

	size_t DependencyIndex::edgeCount(SourceKind kind) const
	{
		size_t count = 0;
		for (const auto& [key, deps] : m_forward)
		{
			for (const auto& [source, roles] : deps)
			{
				count += kind == source.m_kind;
			}
		}
		return count;
	}

	Result<Unit> RegistrySnapshot::readable() const
	{
		switch (m_mode)
		{
		case RegistryMode::Ready:
			return Unit{};
		case RegistryMode::Empty:
			return Error("BODY_NOT_ACTIVE", "No active body");
		case RegistryMode::Pending:
			return Error("REGISTRY_PENDING", "Assembly required");
		case RegistryMode::Closed:
			return Error("REGISTRY_CLOSED", "Runtime closed");
		default:
			return Error("REGISTRY_INVALID", "Untrusted snapshot");
		}
	}

	Result<RegistryEntry> RegistrySnapshot::get(const InstanceHandle& handle) const
	{
		Result<Unit> valid = readable();
		if (!valid.ok())
		{
			return valid.error();
		}
		if (handle.m_scope != m_scope || handle.m_key.m_body_id != m_scope.m_body_id || handle.m_key.m_epoch != m_scope.m_epoch)
		{
			return Error("BODY_STALE_EPOCH", "Wrong registry scope");
		}
		const auto mIter = m_entries.find(handle.m_key);
		if (m_entries.end() == mIter)
		{
			return Error(container::with(m_providers, handle.m_key.m_provider_id) ? "PROVIDER_STALE_GENERATION" : "PROVIDER_RETIRED", "Obsolete instance", handle.m_key.m_provider_id);
		}
		return mIter->second;
	}

	Result<QueryResult> RegistrySnapshot::list(bool onlyAvailable) const
	{
		Result<Unit> valid = readable();
		if (!valid.ok())
		{
			return valid.error();
		}
		QueryResult result{ m_scope, m_revision, m_entries.size(), {} };
		for (const auto& [def, keys] : m_definitions)
		{
			for (const auto& key : keys)
			{
				if (!onlyAvailable || Availability::Available == m_entries.at(key).m_assessment.m_status)
				{
					result.m_items.push_back({ m_scope, key });
				}
			}
		}
		return result;
	}

	Result<QueryResult> RegistrySnapshot::find(const DefinitionKey& minimum, bool onlyAvailable) const
	{
		Result<Unit> valid = readable();
		if (!valid.ok())
		{
			return valid.error();
		}
		QueryResult result{ m_scope, m_revision, 0, {} };
		for (auto mIter = m_definitions.lower_bound(minimum); m_definitions.end() != mIter && mIter->first.supports(minimum); ++mIter)
		{
			result.m_matched_count += mIter->second.size();
			for (const auto& key : mIter->second)
			{
				if (!onlyAvailable || Availability::Available == m_entries.at(key).m_assessment.m_status)
				{
					result.m_items.push_back({ m_scope, key });
				}
			}
		}
		if (0 == result.m_matched_count)
		{
			return Error("NO_CAPABILITY", "No compatible instance", minimum.m_name);
		}
		return result;
	}

	Result<_TyDependencies> RegistrySnapshot::dependencies(const InstanceHandle& handle) const
	{
		Result<RegistryEntry> item = get(handle);
		if (!item.ok())
		{
			return item.error();
		}
		return m_index.dependencies(handle.m_key);
	}

	Result<std::vector<InstanceHandle>> RegistrySnapshot::dependents(const RegistryScope& scope, const SourceKey& source) const
	{
		Result<Unit> valid = readable();
		if (!valid.ok())
		{
			return valid.error();
		}
		if (scope != m_scope)
		{
			return Error("BODY_STALE_EPOCH", "Wrong source scope");
		}
		std::vector<InstanceHandle> out;
		for (const auto& key : m_index.dependents(source))
		{
			out.push_back({ m_scope, key });
		}
		std::ranges::sort(out, [this](const InstanceHandle& a, const InstanceHandle& b)
		{
			const DefinitionKey& left = m_entries.at(a.m_key).m_instance.getDefinitionKey();
			const DefinitionKey& right = m_entries.at(b.m_key).m_instance.getDefinitionKey();
			return left == right ? KeyOrder{}(a.m_key, b.m_key) : left < right;
		});
		return out;
	}

	bool RegistrySnapshot::verify() const
	{
		std::map<DefinitionKey, _TyKeys> definitions;
		for (const auto& [key, entry] : m_entries)
		{
			const auto mIter = m_providers.find(key.m_provider_id);
			if (key.m_body_id != m_scope.m_body_id || key.m_epoch != m_scope.m_epoch || key != entry.m_assessment.m_key || m_providers.end() == mIter || key.m_generation != mIter->second)
			{
				return false;
			}
			definitions[entry.m_instance.getDefinitionKey()].insert(key);
		}
		return definitions == m_definitions && m_index.verify(m_entries);
	}
}

#include <robotmind/execution/resources.h>

namespace robotmind::execution
{
	ResourceManager::ResourceManager(const RegistryScope& scope, const _TyNames& keys, const std::map<std::string, _TyNames>& groups) : m_scope(scope), m_keys(keys), m_groups(groups)
	{
		for (const auto& [group, members] : groups)
		{
			if (group.empty() || members.empty() || !m_keys.insert(group).second)
			{
				throw Error("INVALID_GROUP", "Invalid resource group", group);
			}
			for (const auto& key : members)
			{
				if (!container::with(keys, key))
				{
					throw Error("UNKNOWN_RESOURCE", "Missing resource", key);
				}
			}
		}
	}

	_TyClaims ResourceManager::expand(const _TyClaims& claims) const
	{
		_TyClaims out = claims;
		for (const auto& [group, members] : m_groups)
		{
			for (const auto& key : members)
			{
				if (container::with(claims, key))
				{
					out[group] = Access::Exclusive;
					break;
				}
			}
		}
		return out;
	}

	const _TyNames& ResourceManager::isolated() const
	{
		return m_isolated;
	}

	ResourceView ResourceManager::view() const
	{
		ResourceView out{ m_scope, m_revision, UINT64_MAX, {} };
		for (const auto& key : m_keys)
		{
			out.m_records.try_emplace(key);
		}
		for (const auto& key : m_isolated)
		{
			out.m_records.at(key).push_back({ "isolation", "", Access::Exclusive, UINT64_MAX });
		}
		for (const auto& [id, lease] : m_live)
		{
			for (const auto& [key, mode] : lease.m_claims)
			{
				out.m_records.at(key).push_back({ lease.m_owner, id, mode, lease.m_until });
			}
		}
		return out;
	}

	void ResourceManager::advance(uint64_t now)
	{
		if (now < m_clock)
		{
			throw Error("CLOCK_REVERSED", "Nonmonotonic clock");
		}
		m_clock = now;
		for (const auto& [id, lease] : m_live)
		{
			if (now >= lease.m_until)
			{
				isolate(lease);
			}
		}
	}

	bool ResourceManager::matches(const Lease& lease) const
	{
		const auto mIter = m_live.find(lease.m_id);
		return m_live.end() != mIter && lease == mIter->second;
	}

	bool ResourceManager::valid(const Lease& lease) const
	{
		if (!matches(lease) || m_clock >= lease.m_until)
		{
			return false;
		}
		for (const auto& [key, mode] : lease.m_claims)
		{
			if (container::with(m_isolated, key))
			{
				return false;
			}
		}
		return true;
	}

	void ResourceManager::isolate(const Lease& lease)
	{
		if (matches(lease))
		{
			for (const auto& [key, mode] : lease.m_claims)
			{
				if (m_isolated.insert(key).second)
				{
					++m_revision;
				}
			}
		}
	}

	Result<Lease> ResourceManager::acquire(const std::string& task, const std::string& owner, const _TyClaims& claims, uint64_t ttl, const Lease* reuse)
	{
		if (task.empty() || owner.empty() || claims.empty() || 0 == ttl || UINT64_MAX - m_clock < ttl || UINT64_MAX == m_revision)
		{
			return Error("INVALID_ARGUMENT", "Invalid lease");
		}
		if (nullptr != reuse && (!valid(*reuse) || task != reuse->m_task))
		{
			return Error("STALE_LEASE", "Carry lease changed");
		}
		Lease lease{ m_scope, "L" + std::to_string(m_revision + 1), task, owner, expand(claims), {}, m_clock, m_clock + ttl, m_revision + 1 };
		ResourceView current = view();
		std::string busy;
		for (const auto& [key, mode] : lease.m_claims)
		{
			if (!container::with(m_keys, key))
			{
				return Error("UNKNOWN_RESOURCE", "Not registered", key);
			}
			if (container::with(m_isolated, key))
			{
				return Error("RESOURCE_ISOLATED", "Isolated", key);
			}
			for (const auto& occupant : current.m_records.at(key))
			{
				if (nullptr != reuse && reuse->m_id == occupant.m_lease && container::with(m_groups, key))
				{
					continue;
				}
				if (Access::Read != mode || Access::Read != occupant.m_access)
				{
					busy += key + "@" + occupant.m_owner + ":" + std::to_string(occupant.m_until) + " ";
				}
			}
			lease.m_tokens[key] = lease.m_revision;
		}
		if (!busy.empty())
		{
			return Error("RESOURCE_BUSY", "Conflicting claims", busy);
		}
		m_live.emplace(lease.m_id, lease);
		++m_revision;
		return lease;
	}

	bool ResourceManager::renew(Lease& lease, uint64_t ttl)
	{
		if (!valid(lease) || 0 == ttl || UINT64_MAX - m_clock < ttl || UINT64_MAX == m_revision)
		{
			return false;
		}
		lease.m_until = m_clock + ttl;
		lease.m_revision = ++m_revision;
		m_live.at(lease.m_id) = lease;
		return true;
	}

	Result<ResourceView> ResourceManager::project(const Lease& lease, const _TyClaims& claims) const
	{
		if (!valid(lease) || lease.m_claims != expand(claims))
		{
			return Error("STALE_LEASE", "Incomplete credentials");
		}
		ResourceView out = view();
		for (const auto& [key, mode] : lease.m_claims)
		{
			container::remove_at(out.m_records.at(key), [&](const strategy::Occupant& item)
			{
				return lease.m_id == item.m_lease;
			});
		}
		return out;
	}

	Result<Lease> ResourceManager::transfer(Lease& lease, const _TyNames& subset, const std::string& owner)
	{
		if (!valid(lease) || subset.empty() || owner.empty() || owner == lease.m_owner || UINT64_MAX == m_revision)
		{
			return Error("STALE_LEASE", "Cannot transfer");
		}
		_TyClaims claims;
		for (const auto& key : subset)
		{
			if (!container::with(lease.m_claims, key) || Access::Exclusive != lease.m_claims.at(key) || container::with(m_groups, key))
			{
				return Error("INVALID_TRANSFER", "Exclusive subset required", key);
			}
			claims[key] = Access::Exclusive;
		}
		Lease carry{ m_scope, "L" + std::to_string(m_revision + 1), lease.m_task, owner, expand(claims), {}, m_clock, lease.m_until, m_revision + 1 };
		for (const auto& [key, mode] : carry.m_claims)
		{
			carry.m_tokens[key] = carry.m_revision;
		}
		for (const auto& [key, mode] : claims)
		{
			lease.m_claims.erase(key);
			lease.m_tokens.erase(key);
		}
		lease.m_revision = ++m_revision;
		m_live.at(lease.m_id) = lease;
		m_live.emplace(carry.m_id, carry);
		return carry;
	}

	bool ResourceManager::release(const Lease& lease)
	{
		const auto mIter = m_released.find(lease.m_id);
		if (m_released.end() != mIter)
		{
			return lease == mIter->second;
		}
		if (!valid(lease))
		{
			return false;
		}
		m_live.erase(lease.m_id);
		m_released.emplace(lease.m_id, lease);
		++m_revision;
		return true;
	}

	bool ResourceManager::settle(const Lease& lease, bool takeover)
	{
		if (!matches(lease))
		{
			return false;
		}
		m_live.erase(lease.m_id);
		for (const auto& [key, mode] : lease.m_claims)
		{
			if (takeover)
			{
				m_isolated.insert(key);
			}
			else
			{
				m_isolated.erase(key);
			}
		}
		++m_revision;
		return true;
	}
}

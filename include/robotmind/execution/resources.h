#pragma once
#include <robotmind/strategy/resolver.h>

namespace robotmind::execution
{
	using strategy::_TyClaims;
	using strategy::_TyNames;
	using strategy::ResourceView;
	struct Lease
	{
		RegistryScope m_scope;
		std::string m_id, m_task, m_owner;
		_TyClaims m_claims;
		std::map<std::string, uint64_t> m_tokens;
		uint64_t m_issued{}, m_until{}, m_revision{};
		bool operator==(const Lease&) const = default;
	};

	class ResourceManager
	{
		RegistryScope m_scope;
		_TyNames m_keys, m_isolated;
		std::map<std::string, _TyNames> m_groups;
		std::map<std::string, Lease> m_live, m_released;
		uint64_t m_revision{ 1 }, m_clock{};
		_TyClaims expand(const _TyClaims& claims) const;
		bool matches(const Lease& lease) const;

	public:
		explicit ResourceManager(const RegistryScope& scope, const _TyNames& keys, const std::map<std::string, _TyNames>& groups = {});
		const _TyNames& isolated() const;
		ResourceView view() const;
		void advance(uint64_t now);
		void isolate(const Lease& lease);
		bool valid(const Lease& lease) const;
		bool release(const Lease& lease);
		bool renew(Lease& lease, uint64_t ttl);
		bool settle(const Lease& lease, bool takeover);
		Result<ResourceView> project(const Lease& lease, const _TyClaims& claims) const;
		Result<Lease> transfer(Lease& lease, const _TyNames& subset, const std::string& owner);
		Result<Lease> acquire(const std::string& task, const std::string& owner, const _TyClaims& claims, uint64_t ttl, const Lease* reuse = nullptr);
	};
}

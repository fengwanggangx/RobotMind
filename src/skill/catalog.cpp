#include <robotmind/strategy/resolver.h>

namespace robotmind::strategy
{
	const std::vector<SkillMatch>& CatalogSnapshot::byEffect(const EffectKey& key) const
	{
		static const std::vector<SkillMatch> empty;
		const auto mIter = m_index.find(key);
		return m_index.end() == mIter ? empty : mIter->second;
	}

	const std::vector<std::string>& CatalogSnapshot::forSkill(const std::string& id, uint64_t version) const
	{
		static const std::vector<std::string> empty;
		const auto mIter = m_skills.find(id);
		return m_skills.end() == mIter || version != mIter->second.m_version ? empty : m_methods.at(id);
	}
}

#include <robotmind/adapters/simulation.h>

namespace robotmind::world
{
	void SimWorld::apply(const Observation& observation)
	{
		m_truth.insert_or_assign(observation.m_key, observation);
	}

	ObservationBatch SimWorld::sample(const WorldScope& scope, const _TyNames& channels, uint64_t seq, uint64_t at, uint64_t ttl, const std::optional<Round>& round) const
	{
		ObservationBatch batch{ scope, seq, at, ttl, {}, round };
		for (const auto& [key, item] : m_truth)
		{
			if (container::with(channels, key.m_symbol))
			{
				batch.m_items.push_back(item);
			}
		}
		return batch;
	}
}

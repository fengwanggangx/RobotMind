#pragma once
#include <robotmind/ports/world.h>

namespace robotmind::world
{
	class SimWorld
	{
		std::map<FactKey, Observation> m_truth;

	public:
		void apply(const Observation& observation);
		ObservationBatch sample(const WorldScope& scope, const _TyNames& channels, uint64_t seq, uint64_t at, uint64_t ttl, const std::optional<Round>& round = {}) const;
	};
}

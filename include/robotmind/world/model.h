#pragma once
#include <robotmind/ports/world.h>

namespace robotmind::world
{
	struct WorldState;
	class WorldModel final : public WorldPort
	{
		std::shared_ptr<WorldState> m_state;
		std::set<WorldScope> m_seen;

	public:
		WorldModel() = default;
		WorldModel(const WorldModel& arg) = delete;
		WorldModel& operator=(const WorldModel& arg) = delete;

		Result<Unit> close(const WorldScope& scope, uint64_t now);
		Result<WorldSnapshot> activate(const WorldScope& scope, const WorldConfig& cfg, uint64_t now);
		Result<std::unique_ptr<ObservationPort>> connect(const std::string& id, uint64_t generation);
		Result<ChangeSet> revoke(const std::string& id, uint64_t generation, uint64_t now);
		Result<ChangeSet> tick(uint64_t now);
		Result<WorldSnapshot> snapshot(uint64_t now) override;
		Result<DependencyReport> recheck(const Dependencies& deps, uint64_t now) override;
		Result<uint64_t> sealFrame(const WorldScope& scope, const Round& round, uint64_t now);
		Result<ImpactToken> invalidate(const Impact& impact, uint64_t now);
		Result<VerificationWindow> beginVerification(const ImpactToken& token, uint64_t after, uint64_t deadline, uint64_t now);
		Result<VerificationReport> verify(const VerificationWindow& window, const Condition& post, const _TyBindings& args, uint64_t now);
		std::vector<ChangeSet> drainChanges();
	};
}

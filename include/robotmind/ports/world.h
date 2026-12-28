#pragma once
#include <robotmind/domain/world.h>

namespace robotmind::world
{
	class WorldPort
	{
	public:
		virtual ~WorldPort() = default;
		virtual Result<WorldSnapshot> snapshot(uint64_t now) = 0;
		virtual Result<DependencyReport> recheck(const Dependencies& deps, uint64_t now) = 0;
	};

	class ObservationPort
	{
	public:
		virtual ~ObservationPort() = default;
		virtual Result<uint64_t> ingest(const ObservationBatch& batch, uint64_t now) = 0;
	};

	Result<Unit> validate(const WorldConfig& cfg);
	Result<EntityRef> selectEntity(const std::vector<EntityRef>& matches);
	Result<Condition> compile(const std::string& json);
	Result<WorldConfig> parseWorld(const std::string& json);
	Result<Evaluation> evaluate(const Condition& condition, const _TyBindings& args, const WorldSnapshot& view, std::optional<uint64_t> after = {}, const std::string& tool = {});
}

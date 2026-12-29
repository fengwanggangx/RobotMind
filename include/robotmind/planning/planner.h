#pragma once
#include <robotmind/strategy/resolver.h>
namespace robotmind::planning
{
	struct Budget
	{
		uint64_t m_depth{ 8 }, m_nodes{ 128 }, m_replans{ 2 }, m_slice{ 8 }, m_capacity{ 1024 };
	};
	struct Goal
	{
		std::string m_source, m_kind, m_object, m_zone;
		world::_TyNames m_surfaces, m_zones;
		bool m_motion{};
		uint64_t m_timeout{};
		world::Condition m_condition;
		bool operator==(const Goal&) const = default;
	};

	struct Plan
	{
		std::string m_status, m_code;
		std::vector<strategy::StepRequest> m_steps;
		std::vector<std::string> m_reasons, m_methods;
		uint64_t m_cost{}, m_nodes{}, m_depth{};
	};

	Result<Goal> parseGoal(const std::string& json);
	Result<Budget> parseBudget(const std::string& json);
	world::_TyBindings bindings(const Goal& goal, const world::WorldSnapshot& view);

	class Planner
	{
		struct Search;
		std::unique_ptr<Search> m_search;

	public:
		~Planner();
		Planner(const Goal& goal, const strategy::ResolutionContext& frame, const Budget& budget, const std::string& task, uint64_t deadline);
		bool advance();
		const Plan& result() const;
	};
}

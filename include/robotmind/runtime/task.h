#pragma once
#include <robotmind/execution/runtime.h>
#include <robotmind/planning/planner.h>
namespace robotmind::task
{
	struct Principal
	{
		std::string m_id, m_authority;
		world::_TyNames m_objects, m_surfaces, m_zones;
		bool m_motion{};
	};
	struct Event
	{
		uint64_t m_seq{}, m_time{}, m_plan{};
		std::string m_type, m_detail, m_step;
		size_t m_after{};
	};
	struct View
	{
		std::string m_id, m_state, m_code, m_step, m_impact{ "NONE" };
		uint64_t m_created{}, m_deadline{}, m_plan{}, m_replans{}, m_nodes{};
		planning::Plan m_current;
		std::vector<planning::Plan> m_retired;
		world::Evaluation m_goal;
		std::vector<Event> m_events;
		std::vector<execution::StepResult> m_history;
		world::_TyNames m_isolated;
	};
	class TaskManager
	{
		struct Task
		{
			planning::Goal m_request, m_goal;
			View m_view;
			std::unique_ptr<planning::Planner> m_search;
			size_t m_cursor{};
			uint64_t m_next{}, m_wake{}, m_boundary{};
			bool m_cancel{}, m_observing{}, m_stop{}, m_failed{};
			std::string m_root;
		};
		execution::Runtime& m_runtime;
		Principal m_principal;
		planning::Budget m_budget;
		std::map<std::string, Task> m_tasks;
		std::map<std::string, std::string> m_keys;
		Task* m_active{};
		void advance();
		void finish(const std::string& state, const std::string& reason);
		void replan(const std::string& reason);
		void issue(strategy::StepRequest step);
		void event(const std::string& type, const std::string& detail = {});

	public:
		TaskManager(execution::Runtime& runtime, const Principal& principal, const planning::Budget& budget);
		TaskManager(const TaskManager& arg) = delete;
		TaskManager& operator=(const TaskManager& arg) = delete;
		void tick(uint64_t until);
		bool busy() const;
		const View* get(const std::string& id) const;
		Result<bool> cancel(const std::string& id);
		Result<std::vector<Event>> subscribe(const std::string& id, uint64_t after) const;
		Result<std::string> submit(const std::string& json, const std::string& key);
	};
}

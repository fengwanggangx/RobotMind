#pragma once
#include "station.h"
#include <robotmind/runtime/task.h>

namespace robotmind::demo
{
	struct Session
	{
		Run m_run;
		task::TaskManager m_tasks;
		explicit Session(const Scenario& scene, const planning::Budget& budget = checked(planning::parseBudget(readFile("configs/planning.json"))), _TyEndpointFactory&& factory = {}) : m_run(scene, checked(parseConfig(readFile("configs/execution.json"))), std::move(factory)), m_tasks(m_run.m_runtime, { "tester", "operator", { scene.m_object }, { "source", "alternate" }, { "delivery" }, true }, budget)
		{
		}

		const task::View& finish(const std::string& id)
		{
			const task::View& v = *m_tasks.get(id);
			while (m_tasks.busy() && "BLOCKED" != v.m_state)
			{
				m_tasks.tick(m_run.m_runtime.now() + 10);
			}
			return v;
		}

		const task::View& run(const std::string& json, const std::string& key = "test")
		{
			return finish(checked(m_tasks.submit(json, key)));
		}

		void publish(const std::string& id)
		{
			for (size_t i = 0; i < 64; ++i)
			{
				m_tasks.tick(m_run.m_runtime.now());
				const task::View& v = *m_tasks.get(id);
				if ("PLAN_PUBLISHED" == v.m_events.back().m_type)
				{
					return;
				}
			}
			require(false, "no plan");
		}

		void change(const std::string& surface)
		{
			uint64_t now = m_run.m_runtime.now() + 1;
			m_run.m_runtime.tick(now);
			m_run.m_station.relocate(surface, now);
		}
	};

	inline std::string delivery(const std::string& item = "box")
	{
		std::string json = readFile("configs/task-deliver.json");
		json.replace(json.find("box"), 3, item);
		return json;
	}
}

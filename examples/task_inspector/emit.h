#pragma once
#include "session.h"

namespace robotmind::demo
{
	inline void emit(const Session& session, const task::View& view, const std::string& name)
	{
		const Run& r = session.m_run;
		r.check();
		size_t cursor = 0;
		uint64_t seq = 0, plan = 0;
		auto write = [&](uint64_t now, const std::string& type, const std::string& step, uint64_t attempt, uint64_t command, const _TyInfo& payload, uint64_t original)
		{
			rapidjson::StringBuffer buffer;
			rapidjson::Writer<rapidjson::StringBuffer> writer(buffer);
			auto put = [&](const char* key, const std::string& value)
			{
				writer.Key(key);
				writer.String(value.c_str());
			};
			auto num = [&](const char* key, uint64_t value)
			{
				writer.Key(key);
				writer.Uint64(value);
			};
			writer.StartObject();
			put("scenario", name);
			put("task_id", view.m_id);
			put("trace_id", view.m_id);
			num("session_id", r.m_fixture.m_scope.m_session);
			num("epoch", r.m_fixture.m_scope.m_epoch);
			num("seq", ++seq);
			num("time_ms", now);
			num("plan_id", plan);
			put("event_type", type);
			put("step_id", step);
			num("attempt_id", attempt);
			num("command_id", command);
			num("execution_seq", original);
			writer.Key("payload");
			writer.StartObject();
			for (const auto& [key, value] : payload)
			{
				put(key.c_str(), value);
			}
			writer.EndObject();
			writer.EndObject();
			std::cout << buffer.GetString() << "\n";
		};
		const auto& log = r.m_runtime.log();
		for (const auto& ev : view.m_events)
		{
			while (cursor < ev.m_after)
			{
				const Record& row = log.at(cursor++);
				_TyInfo payload = row.m_payload;
				payload["stage"] = row.m_stage;
				write(row.m_now, row.m_type, row.m_step, row.m_attempt, row.m_command, payload, row.m_seq);
			}
			plan = ev.m_plan;
			_TyInfo payload{ { "detail", ev.m_detail } };
			if ("TASK_TERMINAL" == ev.m_type || "BLOCKED" == ev.m_type)
			{
				payload["state"] = view.m_state;
				payload["reason"] = view.m_code;
				payload["nodes"] = std::to_string(view.m_nodes);
				payload["replans"] = std::to_string(view.m_replans);
				payload["impact"] = view.m_impact;
				for (const auto& [key, revision] : view.m_goal.m_dependencies.m_versions)
				{
					payload["fact/" + key.m_symbol + "/" + key.m_id] = std::to_string(revision);
				}
			}
			write(ev.m_time, ev.m_type, ev.m_step, 0, 0, payload, 0);
		}
	}
}

#include "offline.h"
#include "session.h"

namespace robotmind::offline
{
	using fixture::checked;
	using fixture::readFile;
	using world::input::require;

	namespace
	{
		using _TyWriter = rapidjson::Writer<rapidjson::StringBuffer>;

		void inspect(const std::string& request, Runtime& runtime, ResourceManager& resources, const std::vector<Command>& calls, StationD* station)
		{
			struct FinishGuard
			{
				StationD* m_station;
				Runtime& m_runtime;

				~FinishGuard()
				{
					if (nullptr != m_station)
					{
						m_station->finish(m_runtime.now());
					}
				}
			} guard{ station, runtime };

			task::TaskManager tasks(runtime, { "tester", "operator", { "bottle" }, {}, {}, false }, checked(planning::parseBudget(readFile("configs/planning.json"))));
			WorldSnapshot initial = runtime.capture().m_world;
			require(!std::holds_alternative<Pose>(initial.find({ "pose" }).m_value) && Truth::True != initial.find({ "Located" }).truth(), "initial pose");
			std::string id = checked(tasks.submit(request, "locate"));
			const task::View& view = *tasks.get(id);
			while (tasks.busy() && "BLOCKED" != view.m_state && runtime.now() <= view.m_deadline + 1000)
			{
				tasks.tick(runtime.now() + 1);
			}
			bool blocked = "BLOCKED" == view.m_state;
			require(!tasks.busy() || blocked, "unfinished task");
			WorldSnapshot current = runtime.capture().m_world;
			bool success = "SUCCEEDED" == view.m_state;
			const Pose* pose = std::get_if<Pose>(&current.find({ "pose" }).m_value);
			const auto& sources = view.m_goal.m_root.m_evidence;
			size_t owners = 0;
			ResourceView leases = resources.view();
			for (const auto& [name, records] : leases.m_records)
			{
				owners += records.size();
			}
			if (!blocked)
			{
				require(0 == owners && resources.isolated().empty() && !runtime.busy() && !runtime.carry().has_value(), "resources");
			}
			if (success)
			{
				require(1 == view.m_history.size() && nullptr != pose && Truth::True == view.m_goal.m_root.m_truth && Truth::True == current.find({ "Located" }).truth(), "goal");
				const StepResult& step = view.m_history.back();
				require("SUCCEEDED" == step.m_state && "VisualLocate" == step.m_method && step.m_proof.has_value() && "VERIFIED" == step.m_proof->m_status && !sources.empty(), "step proof");
				if (nullptr != station)
				{
					require(!station->history().empty() && 2 == sources.size(), "source count");
					const vision::Trace& trace = station->history().back();
					for (const auto& ev : sources)
					{
						require(ev.m_sample > step.m_after && ev.m_sample == trace.m_sample && ev.m_until > current.m_now && ev.m_seq == trace.m_sequence && ev.m_round.has_value() && ev.m_round->m_frame == trace.m_capture && ev.m_source == station->m_profile.m_source && ev.m_generation == calls.back().m_identity.m_endpoint.m_key.m_generation, "proof owner");
					}
				}
			}
			rapidjson::StringBuffer buffer;
			_TyWriter out(buffer);
			auto text = [&](const char* key, const std::string& value)
			{
				out.Key(key);
				out.String(value.c_str());
			};
			auto num = [&](const char* key, uint64_t value)
			{
				out.Key(key);
				out.Uint64(value);
			};
			auto array = [&](const char* key)
			{
				out.Key(key);
				out.StartArray();
			};
			out.StartObject();
			text("mode", nullptr == station ? "sim" : "replay");
			text("body", current.m_scope.m_body);
			num("session_id", current.m_scope.m_session);
			num("epoch", current.m_scope.m_epoch);
			text("task", id);
			text("state", view.m_state);
			text("code", view.m_code);
			text("impact", view.m_impact);
			num("plan", view.m_plan);
			num("now_ms", current.m_now);
			num("deadline_ms", view.m_deadline);
			num("initial_world", initial.m_revision);
			num("world", current.m_revision);
			num("owners", owners);
			num("isolated", resources.isolated().size());
			out.Key("initial_pose");
			out.Null();
			out.Key("request");
			out.RawValue(request.data(), request.size(), rapidjson::kObjectType);
			out.Key("pose");
			if (success)
			{
				out.StartObject();
				text("frame", pose->m_frame);
				num("calibration_revision", pose->m_calibration);
				array("xyz_m");
				for (double v : pose->m_xyz)
				{
					out.Double(v);
				}
				out.EndArray();
				array("xyzw");
				for (double v : pose->m_rotation)
				{
					out.Double(v);
				}
				out.EndArray();
				out.EndObject();
			}
			else
			{
				out.Null();
			}
			array("steps");
			for (const auto& step : view.m_history)
			{
				out.StartObject();
				text("step", step.m_verified_step);
				text("method", step.m_method);
				text("state", step.m_state);
				text("code", step.m_code);
				text("proof", step.m_proof.has_value() ? step.m_proof->m_status : "");
				num("world", step.m_verified_world);
				num("after", step.m_after);
				num("finished", step.m_finished);
				out.EndObject();
			}
			out.EndArray();
			array("sources");
			for (const auto& ev : sources)
			{
				out.StartObject();
				text("channel", ev.m_key.m_symbol);
				text("source", ev.m_source);
				num("generation", ev.m_generation);
				num("sequence", ev.m_seq);
				num("sample_ms", ev.m_sample);
				num("until_ms", ev.m_until);
				if (ev.m_round.has_value())
				{
					num("frame_id", ev.m_round->m_frame);
				}
				out.EndObject();
			}
			out.EndArray();
			size_t motion = 0;
			array("calls");
			for (const auto& cmd : calls)
			{
				const Identity& identity = cmd.m_identity;
				if (cmd.m_effect.has_value() || ("camera.capture" != cmd.m_operation.m_name && "scene.observe" != cmd.m_operation.m_name))
				{
					++motion;
				}
				out.StartObject();
				text("operation", cmd.m_operation.m_name);
				text("provider", identity.m_endpoint.m_key.m_provider_id);
				text("task", identity.m_task);
				text("step", identity.m_step);
				num("id", identity.m_id);
				num("generation", identity.m_endpoint.m_key.m_generation);
				num("attempt", identity.m_attempt);
				num("authority", cmd.m_authority);
				num("at", cmd.m_at);
				num("deadline", cmd.m_deadline);
				array("leases");
				for (const auto& lease : cmd.m_leases)
				{
					for (const auto& [key, mode] : lease.m_claims)
					{
						out.StartObject();
						text("lease", lease.m_id);
						text("resource", key);
						text("access", Access::Read == mode ? "read" : "exclusive");
						num("until", lease.m_until);
						num("token", lease.m_tokens.at(key));
						out.EndObject();
					}
				}
				out.EndArray();
				out.EndObject();
			}
			out.EndArray();
			num("motion_tool_starts", motion);
			require(0 == motion, "read only");
			array("task_events");
			for (const auto& ev : view.m_events)
			{
				out.StartObject();
				text("type", ev.m_type);
				text("detail", ev.m_detail);
				num("at", ev.m_time);
				num("after", ev.m_after);
				out.EndObject();
			}
			out.EndArray();
			array("events");
			for (const auto& ev : runtime.log())
			{
				out.StartObject();
				num("seq", ev.m_seq);
				num("at", ev.m_now);
				num("command", ev.m_command);
				text("step", ev.m_step);
				text("type", ev.m_type);
				out.Key("data");
				out.StartObject();
				for (const auto& [key, value] : ev.m_payload)
				{
					text(key.c_str(), value);
				}
				out.EndObject();
				out.EndObject();
			}
			out.EndArray();
			if (nullptr != station)
			{
				text("recognizer", vision::version);
				text("endpoint_error", station->m_error);
				array("frames");
				for (const auto& trace : station->history())
				{
					out.StartObject();
					num("capture", trace.m_capture);
					num("observe", trace.m_observe);
					num("sequence", trace.m_sequence);
					num("sample_ms", trace.m_sample);
					num("receive_ms", trace.m_received);
					num("calibration_revision", trace.m_revision);
					text("color_sha256", trace.m_color);
					text("depth_sha256", trace.m_depth);
					text("calibration_sha256", trace.m_calibration);
					text("missing", trace.m_reason);
					out.EndObject();
				}
				out.EndArray();
				array("replies");
				for (const auto& ev : station->m_replies)
				{
					out.StartObject();
					num("command", ev.m_identity.m_id);
					num("reply_ms", ev.m_sample);
					text("state", ev.m_state);
					if (ev.m_batch.has_value())
					{
						const auto vIter = std::find_if(ev.m_output.begin(), ev.m_output.end(), [](const Argument& item)
						{
							return "unknown_reasons" == item.m_name;
						});
						const PropertyValue::_TyArray* reasons = ev.m_output.end() == vIter ? nullptr : std::get_if<PropertyValue::_TyArray>(&vIter->m_value.m_value);
						if (nullptr != reasons)
						{
							array("unknown_reasons");
							for (const auto& reason : *reasons)
							{
								const std::string* textValue = std::get_if<std::string>(&reason.m_value);
								if (nullptr != textValue)
								{
									out.String(textValue->c_str());
								}
							}
							out.EndArray();
						}
					}
					out.EndObject();
				}
				out.EndArray();
				array("submissions");
				for (const auto& record : station->m_submissions)
				{
					out.StartObject();
					num("at", record.m_at);
					num("revision", record.m_revision);
					num("sample_ms", record.m_batch.m_sample);
					num("sequence", record.m_batch.m_seq);
					num("frame_id", record.m_batch.m_round->m_frame);
					text("error", record.m_error);
					for (const auto& item : record.m_batch.m_items)
					{
						text(item.m_key.m_symbol.c_str(), item.m_missing);
					}
					out.EndObject();
				}
				out.EndArray();
			}
			out.EndObject();
			std::cout << buffer.GetString() << "\n";
		}

		void run(const std::string& request, const Options& options)
		{
			planning::Goal goal = checked(planning::parseGoal(request));
			if ("locate" != goal.m_kind || "bottle" != goal.m_object || goal.m_motion || goal.m_timeout > 5000 || "operator_console" != goal.m_source)
			{
				throw Error("PERMISSION_DENIED", "Expected read-only bottle localization", "goal");
			}
			if (options.m_manifest.empty())
			{
				fixture::Scenario scene = demo::scenario("robot_d", "bottle");
				scene.m_pose = false;
				demo::Run sim(scene);
				inspect(request, sim.m_runtime, sim.m_resources, sim.m_station.m_calls, nullptr);
				return;
			}
			Config cfg = checked(parseConfig(readFile("configs/execution.json")));
			StationD station(options, cfg);
			ResourceManager resources(station.m_profile.m_scope, station.m_keys);
			std::shared_ptr<const CatalogSnapshot> catalog = std::make_shared<const CatalogSnapshot>(checked(strategy::compileCatalog(readFile("configs/skills.json"), readFile("configs/strategies.json"))));
			Runtime runtime(station, resources, cfg, station.m_profile, catalog);
			inspect(request, runtime, resources, station.m_calls, &station);
		}
	}
}

int main(int argc, char** argv)
{
	using namespace robotmind;
	try
	{
		offline::Options options;
		if (4 == argc && std::string("replay") == argv[1] && '\0' != argv[2][0])
		{
			options.m_manifest = argv[2];
		}
		else if (3 != argc || std::string("sim") != argv[1])
		{
			std::cerr << "PerceptionInspector sim request.json | replay manifest.json request.json\n";
			return 2;
		}
		offline::run(fixture::readFile(argv[argc - 1]), options);
		return 0;
	}
	catch (const Error& err)
	{
		rapidjson::StringBuffer buffer;
		rapidjson::Writer<rapidjson::StringBuffer> out(buffer);
		out.StartObject();
		out.Key("code");
		out.String(err.m_code.c_str());
		out.Key("path");
		out.String(err.m_path.c_str());
		out.Key("message");
		out.String(err.m_message.c_str());
		out.EndObject();
		std::cerr << buffer.GetString() << "\n";
		return 1;
	}
	catch (const std::exception& err)
	{
		rapidjson::StringBuffer buffer;
		rapidjson::Writer<rapidjson::StringBuffer> out(buffer);
		out.StartObject();
		out.Key("code");
		out.String("INTERNAL_ERROR");
		out.Key("path");
		out.String("");
		out.Key("message");
		out.String(err.what());
		out.EndObject();
		std::cerr << buffer.GetString() << "\n";
		return 1;
	}
}

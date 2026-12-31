#include "fixture.h"
#include "offline.h"

namespace robotmind::offline
{
	using fixture::checked;
	using fixture::readFile;
	using world::input::require;

	namespace
	{
		struct Trial
		{
			Config m_cfg{ checked(parseConfig(readFile("configs/execution.json"))) };
			StationD m_station;
			ResourceManager m_resources;
			Runtime m_runtime;
			task::TaskManager m_tasks;
			std::string m_id;

			explicit Trial(const Options& options) : m_station(options, m_cfg), m_resources(m_station.m_profile.m_scope, m_station.m_keys), m_runtime(m_station, m_resources, m_cfg, m_station.m_profile, std::make_shared<const CatalogSnapshot>(checked(strategy::compileCatalog(readFile("configs/skills.json"), readFile("configs/strategies.json"))))), m_tasks(m_runtime, { "tester", "operator", { "bottle" }, {}, {}, false }, checked(planning::parseBudget(readFile("configs/planning.json"))))
			{
				m_id = checked(m_tasks.submit(readFile("configs/task-locate.json"), "locate"));
			}

			void check(const std::string& test, bool success)
			{
				for (size_t i = 0; m_tasks.busy() && i < 6500; ++i)
				{
					m_tasks.tick(m_runtime.now() + 1);
				}
				const task::View& view = *m_tasks.get(m_id);
				require(!m_tasks.busy() && (success ? "SUCCEEDED" : "FAILED") == view.m_state, test + " " + view.m_state + " " + view.m_code);
				require(!m_runtime.busy() && !m_runtime.carry().has_value() && m_resources.isolated().empty() && m_runtime.missing().empty(), "uncleared");
				ResourceView resources = m_resources.view();
				for (const auto& [key, owners] : resources.m_records)
				{
					require(owners.empty(), "owner");
				}
				for (const auto& cmd : m_station.m_calls)
				{
					require(!cmd.m_effect.has_value() && 1 == cmd.m_authority && !cmd.m_leases.empty(), "read authority");
					for (const auto& lease : cmd.m_leases)
					{
						for (const auto& [key, access] : lease.m_claims)
						{
							require(Access::Read == access && cmd.m_at < lease.m_until, "read lease");
						}
					}
				}
				require(success == (Truth::True == view.m_goal.m_root.m_truth), test + " terminal evidence");
				std::cout << "PASS " << test << " " << view.m_state << " " << view.m_code << " " << m_station.m_calls.size() << " " << m_runtime.now() << "\n";
				m_station.finish(m_runtime.now());
			}
		};

		void timing(const std::string& single, const std::string& recovery, uint64_t age)
		{
			bool valid = 599 == age;
			std::string suffix = std::to_string(age);
			// Deliver both capture replies 222 ms after completion. The second
			// observe gate runs at 704..706 ms for a frame exposed at 105 ms.
			Options gate{ recovery };
			gate.m_recognition_ms = age - 599;
			gate.m_delivery_ms = 222;
			Trial early(gate);
			early.check("gate_" + suffix, valid);
			const auto& log = early.m_runtime.log();
			const auto vIter = std::find_if(log.begin(), log.end(), [](const Record& ev)
			{
				return "GATE" == ev.m_type && 4 == ev.m_command;
			});
			require(log.end() != vIter && vIter->m_now == 105 + age && (valid ? "ALLOW" : "DENY") == vIter->m_payload.at("decision") && (valid ? 4u : 3u) == early.m_station.m_calls.size(), "observe gate");
			if (!valid)
			{
				require("INVALID_FRAME" == vIter->m_payload.at("reason"), "gate reason");
			}
			Options ingest{ single };
			ingest.m_recognition_ms = age - 5;
			Trial late(ingest);
			late.check("ingest_" + suffix, valid);
			require(1 == late.m_station.m_submissions.size(), "ingest count");
			const Submission& record = late.m_station.m_submissions.front();
			require(age == record.m_at - record.m_batch.m_sample && (valid ? "" : "EXPIRED") == record.m_error, "ingest expiry");
			Trial review(Options{ single });
			for (size_t i = 0; i < 64 && !review.m_runtime.busy(); ++i)
			{
				review.m_tasks.tick(0);
			}
			require(review.m_runtime.busy(), "review start");
			review.m_runtime.tick(5 + age);
			require(!review.m_runtime.busy(), "review step completed");
			review.m_tasks.tick(5 + age);
			const task::View& task = *review.m_tasks.get(review.m_id);
			require(1 == task.m_history.size() && "SUCCEEDED" == task.m_history[0].m_state && 5 + age == task.m_goal.m_now && valid == (Truth::True == task.m_goal.m_root.m_truth), "terminal recheck");
			review.check("review_" + suffix, valid);
		}

		void mismatch(const std::string& path, const std::string& test)
		{
			Options options{ path };
			options.m_filter = [&](Reply& reply)
			{
				if (!reply.m_batch.has_value())
				{
					return;
				}
				ObservationBatch& batch = *reply.m_batch;
				if ("sample" == test)
				{
					++batch.m_sample;
				}
				else if ("object" == test)
				{
					batch.m_round->m_track = "box";
				}
				else if ("batch" == test)
				{
					batch.m_items[0].m_value = false;
				}
				else if ("output" == test)
				{
					reply.m_output[0].m_value.m_value = PropertyValue::_TyArray{};
				}
				else if ("reasons" == test)
				{
					reply.m_output[1].m_value.m_value = PropertyValue::_TyArray{ { std::string("WRONG_MARKER") } };
				}
				else if ("sequence" == test)
				{
					++batch.m_seq;
				}
				else if ("round" == test)
				{
					++batch.m_round->m_frame;
				}
				else if ("alignment" == test)
				{
					batch.m_aligned = false;
				}
				else
				{
					batch.m_scope.m_session++;
				}
			};
			Trial invalid(options);
			invalid.check(test, false);
			require(2 == invalid.m_station.m_calls.size() && invalid.m_station.m_submissions.empty(), "no bad submission");
		}

		void run(const std::string& single, const std::string& recovery)
		{
			for (uint64_t age : { 599, 600, 601 })
			{
				timing(single, recovery, age);
			}
			for (const char* test : { "sample", "object", "batch", "output", "reasons", "sequence", "round", "alignment", "session" })
			{
				mismatch(single, test);
			}
			for (replay::Fault fault : { replay::Fault::Reject, replay::Fault::Corrupt, replay::Fault::Disconnect, replay::Fault::Drop })
			{
				Options options{ single };
				options.m_injection.emplace(101, fault, 0);
				Trial fail(options);
				fail.check("capture_" + std::to_string(static_cast<int>(fault)), false);
				require((replay::Fault::Reject == fault ? 0u : 1u) == fail.m_station.m_calls.size() && fail.m_station.m_submissions.empty(), "no observe");
			}
			Options timeout{ single };
			timeout.m_recognition_ms = 800;
			Trial expired(timeout);
			expired.check("observe_timeout", false);
			require(expired.m_station.m_submissions.empty(), "timeout");
		}
	}
}

int main(int argc, char** argv)
{
	if (3 != argc)
	{
		return 2;
	}
	try
	{
		robotmind::offline::run(argv[1], argv[2]);
		return 0;
	}
	catch (const robotmind::Error& err)
	{
		std::cerr << err.m_code << " " << err.m_path << " " << err.m_message << "\n";
		return 1;
	}
}

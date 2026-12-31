#include "emit.h"

namespace robotmind::demo
{
	class RejectingEndpoint final : public PerceptionEndpoint
	{
		std::vector<Command>& m_attempts;

	public:
		RejectingEndpoint(const InstanceHandle& instance, const DefinitionKey& operation, std::vector<Command>& attempts) : PerceptionEndpoint(instance, operation), m_attempts(attempts)
		{
		}

		void reset() override
		{
		}

		Result<Unit> start(const Command& cmd) override
		{
			m_attempts.push_back(cmd);
			return Error("LOCAL_REJECTION", "Device refused");
		}

		Reply finish(const Command&, uint64_t) override
		{
			throw Error("UNEXPECTED_COMPLETION", "Rejected command");
		}
	};

	void checkAssembly()
	{
		Config cfg = checked(parseConfig(readFile("configs/execution.json")));
		for (const std::string& role : { std::string("camera.capture"), std::string("scene.observe") })
		{
			for (const std::string& fault : { std::string("missing"), std::string("version"), std::string("generation") })
			{
				Fixture fixture(scenario("robot_d", "bottle"));
				std::vector<Command> attempts;
				bool rejected = false;
				try
				{
					Station station(fixture, cfg, 0, [&](const InstanceHandle& instance, const DefinitionKey& operation) -> std::unique_ptr<PerceptionEndpoint>
					{
						InstanceHandle bound = instance;
						DefinitionKey contract = operation;
						if (role == operation.m_name)
						{
							if ("missing" == fault)
							{
								return nullptr;
							}
							if ("version" == fault)
							{
								++contract.m_major;
							}
							else
							{
								++bound.m_key.m_generation;
							}
						}
						return std::make_unique<RejectingEndpoint>(bound, contract, attempts);
					});
				}
				catch (const Error& err)
				{
					rejected = ("missing" == fault ? "MISSING_ENDPOINT" : "ENDPOINT_MISMATCH") == err.m_code && role == err.m_message;
				}
				require(rejected && attempts.empty(), role + " " + fault);
				std::cout << "PASS " << role << " " << fault << "\n";
			}
		}
	}

	void rejectCapture()
	{
		Scenario scene = scenario("robot_d", "bottle");
		scene.m_pose = false;
		std::vector<Command> attempts;
		Session session(scene, checked(planning::parseBudget(readFile("configs/planning.json"))), [&](const InstanceHandle& instance, const DefinitionKey& operation)
		{
			return std::make_unique<RejectingEndpoint>(instance, operation, attempts);
		});
		Run& run = session.m_run;
		Station& station = run.m_station;
		std::string id = checked(session.m_tasks.submit(readFile("configs/task-locate.json"), "test"));
		for (uint64_t now = 10; session.m_tasks.busy() && now <= 5000; now += 10)
		{
			session.m_tasks.tick(now);
		}
		const task::View& view = *session.m_tasks.get(id);
		emit(session, view, "D.reject");
		require(1 == attempts.size(), "capture rejection count");
		const Command& cmd = attempts.front();
		require("camera.capture" == cmd.m_operation.m_name && "capture" == cmd.m_identity.m_role && "s1" == cmd.m_identity.m_step && 1 == cmd.m_identity.m_id && !cmd.m_leases.empty(), "wrong request");
		require(!session.m_tasks.busy() && !run.m_runtime.busy() && "FAILED" == view.m_state && "LOCAL_REJECTION" == view.m_code, "bounded failure " + view.m_state + " " + view.m_code);
		require(1 == run.events("LOCAL_REJECT") && 0 == run.events("START") && station.m_calls.empty() && 0 == run.count("scene.observe"), "unexpected start");
		require(0 == run.events("VERIFY") && 0 == run.events("SUCCEEDED") && Truth::True != view.m_goal.m_root.m_truth, "unexpected verification");
		ResolutionContext final = run.m_runtime.capture();
		require(Truth::True != final.m_world.find({ "Located" }).truth() && !std::holds_alternative<Pose>(final.m_world.find({ "pose" }).m_value), "invented location");
		require(!run.m_runtime.carry().has_value() && run.m_resources.isolated().empty() && station.m_tokens.empty() && 1 == run.events("RELEASE"), "resources");
	}
}

int main(int argc, char** argv)
{
	try
	{
		if (2 == argc && "--assembly" == std::string_view(argv[1]))
		{
			robotmind::demo::checkAssembly();
			return 0;
		}
		robotmind::demo::require(1 == argc, "PerceptionTests [--assembly]");
		robotmind::demo::rejectCapture();
		return 0;
	}
	catch (const robotmind::Error& err)
	{
		std::cerr << err.m_code << " " << err.m_path << " " << err.m_message << "\n";
		return 1;
	}
}

#pragma once
#include "fixture.h"
#include "perception.h"
#include <robotmind/adapters/sim_perception.h>
#include <robotmind/execution/runtime.h>

namespace robotmind::demo
{
	using namespace fixture;
	using namespace execution;

	struct Fault
	{
		std::string m_stage, m_kind, m_step, m_when, m_role;
		uint64_t m_occurrence{ 1 }, m_seen{};
		bool m_hit{};
	};

	class Station final : public Ports, private simulation::FrameSource
	{
		Fixture& m_fixture;
		bool m_alternate{};
		SimWorld m_scene;
		std::unique_ptr<ObservationPort> m_body;
		Pose m_pose;
		std::string m_attached;
		bool m_source{ true }, m_pad{}, m_ready{ true }, m_identity{ true }, m_frozen{}, m_missing{}, m_renew{ true }, m_stopped{}, m_drop{};
		uint64_t m_seq{}, m_round{}, m_body_seq{ 1 }, m_ttl{}, m_stop{}, m_last_sample{};
		std::optional<Command> m_work;
		uint64_t m_effect_at{ UINT64_MAX };
		std::map<uint64_t, Events> m_queue;
		_TyNames m_faults;
		simulation::Perception m_simulation;
		PerceptionRoutes m_perception;
		void disconnect(uint64_t now);
		bool has(const std::string& kind) const;
		ObservationBatch sample(uint64_t at);
		ObservationBatch capture(uint64_t now) override;
		Reply execute(const Command& cmd, uint64_t now);
		Result<Unit> start(const Command& cmd) override;
		void close(uint64_t now) override;
		void cancel(const Identity& id) override;
		void stop(uint64_t id, const _TyNames& targets, uint64_t now) override;
		bool review(uint64_t id, const std::string& authority, bool takeover, uint64_t now) override;
		bool reset(uint64_t id, const std::string& authority, uint64_t now) override;
		Events poll(uint64_t now) override;
		uint64_t wake() const override;
		Authority authority() const override;
		bool assign(const Authority& grant) override;
		bool renewAllowed() const override;
		void refresh(uint64_t now, bool held) override;
		bool submit(const ObservationBatch& batch, uint64_t now) override;
		WorldSnapshot snapshot(uint64_t now) override;
		_TyQuery frame(uint64_t now) override;
		std::shared_ptr<const ResolutionPort> resolver() const override
		{
			return m_resolver;
		}
		ImpactToken invalidate(const Impact& impact, uint64_t now) override;
		VerificationWindow open(const ImpactToken& token, uint64_t after, uint64_t deadline) override;
		VerificationReport verify(const VerificationWindow& window, const Condition& post, const _TyBindings& args, uint64_t now) override;

	public:
		std::shared_ptr<const ResolutionPort> m_resolver{ std::make_shared<StrategyResolver>() };
		Authority m_authority;
		std::vector<Fault> m_script;
		std::vector<Command> m_calls;
		std::vector<ImpactToken> m_tokens;
		std::vector<VerificationWindow> m_windows;
		size_t m_cancels{}, m_stops{};
		bool m_disable_refresh{}, m_no_ack{}, m_no_renew{};
		const std::vector<Record>* m_disconnect_after_bind{};

		Station(const Station& arg) = delete;
		Station& operator=(const Station& arg) = delete;
		Station(Fixture& fixture, const Config& cfg, uint64_t now = 0, _TyEndpointFactory&& factory = {});
		void relocate(const std::string& surface, uint64_t now);
		void inject(uint64_t at, Events&& events);
	};

	_TyNames keys(const Fixture& fixture);
	Scenario scenario(const std::string& body, const std::string& object);
	std::string jsonLog(const Fixture& fixture, const Runtime& runtime, const std::string& scenario);

	struct Run
	{
		Config m_cfg;
		Fixture m_fixture;
		Station m_station;
		ResourceManager m_resources;
		Runtime m_runtime;
		explicit Run(const Scenario& scene, const Config& cfg = checked(parseConfig(readFile("configs/execution.json"))), _TyEndpointFactory&& factory = {});
		Request request(const std::string& skill, const std::string& step) const;
		const StepResult& run(const Request& req);
		const StepResult& pick();
		const StepResult& place();
		size_t count(const std::string& op) const;
		size_t events(const std::string& name) const;
		void check() const;
	};
}

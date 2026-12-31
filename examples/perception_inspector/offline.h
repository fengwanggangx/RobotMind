#pragma once
#include "perception.h"
#include <robotmind/adapters/observe.h>
#include <robotmind/adapters/replay.h>
#include <robotmind/capability/runtime.h>
#include <robotmind/runtime/task.h>
#include <robotmind/strategy/resolver.h>
#include <robotmind/world/model.h>

namespace robotmind::offline
{
	using namespace execution;
	using namespace world;

	struct Options
	{
		std::filesystem::path m_manifest;
		std::optional<replay::Injection> m_injection;
		uint64_t m_recognition_ms{ 1 }, m_delivery_ms{};
		std::function<void(Reply&)> m_filter;
	};

	struct Submission
	{
		ObservationBatch m_batch;
		uint64_t m_at{}, m_revision{};
		std::string m_error;
	};

	class StationD final : public Ports
	{
		BodyManager m_manager;
		CapabilityRuntime m_registry{ m_manager };
		WorldModel m_model;
		WorldScope m_scope;
		WorldConfig m_config;
		std::unique_ptr<ObservationPort> m_body, m_sensor;
		std::shared_ptr<const strategy::ResolutionPort> m_resolver{ std::make_shared<strategy::StrategyResolver>() };
		std::unique_ptr<demo::PerceptionRoutes> m_routes;
		// The route table owns both endpoints until session destruction.
		replay::FileCapture* m_camera{};
		vision::Observe* m_vision{};
		Authority m_grant{ "operator", "", "bottle", { "camera.capture", "scene.observe" }, {}, 1 };
		std::optional<Command> m_work;
		std::optional<Reply> m_delivery;
		uint64_t m_due{ UINT64_MAX }, m_health{};
		bool m_stopped{};
		Events m_events;
		Options m_options;

		void clear();
		void close(uint64_t now) override;
		void cancel(const Identity& id) override;
		void refresh(uint64_t now, bool held) override;
		void stop(uint64_t id, const _TyNames& targets, uint64_t now) override;
		bool renewAllowed() const override;
		bool assign(const Authority& grant) override;
		bool submit(const ObservationBatch& batch, uint64_t now) override;
		bool reset(uint64_t id, const std::string& authority, uint64_t now) override;
		bool review(uint64_t id, const std::string& authority, bool takeover, uint64_t now) override;
		uint64_t wake() const override;
		Events poll(uint64_t now) override;
		Authority authority() const override;
		_TyQuery frame(uint64_t now) override;
		WorldSnapshot snapshot(uint64_t now) override;
		Result<Unit> start(const Command& cmd) override;
		std::shared_ptr<const strategy::ResolutionPort> resolver() const override;
		ImpactToken invalidate(const Impact& impact, uint64_t now) override;
		VerificationWindow open(const ImpactToken& token, uint64_t after, uint64_t deadline) override;
		VerificationReport verify(const VerificationWindow& window, const Condition& post, const _TyBindings& args, uint64_t now) override;

	public:
		BindingProfile m_profile;
		_TyNames m_keys;
		std::vector<Command> m_calls;
		std::vector<Reply> m_replies;
		std::vector<Submission> m_submissions;
		std::string m_error;

		StationD(const Options& options, const Config& cfg);
		const std::vector<vision::Trace>& history() const;
		WorldSnapshot view(uint64_t now);
		void finish(uint64_t now);
	};
}

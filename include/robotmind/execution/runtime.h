#pragma once
#include <robotmind/execution/resources.h>
#include <unordered_map>

namespace robotmind::execution
{
	using strategy::_TyRoles;
	using strategy::BindingProfile;
	using strategy::BoundStep;
	using strategy::CarryView;
	using strategy::CatalogSnapshot;
	using strategy::CombinationReport;
	using strategy::ResolutionContext;
	using strategy::SkillSpec;
	using strategy::StepRequest;
	using strategy::StrategySpec;
	using world::_TyBindings;
	using world::Condition;
	using world::Impact;
	using world::ImpactKind;
	using world::ImpactToken;
	using world::ObservationBatch;
	using world::Truth;
	using world::VerificationReport;
	using world::VerificationWindow;
	using world::WorldSnapshot;
	using _TyArgs = std::vector<Argument>;
	using _TyInfo = std::map<std::string, std::string>;

	struct Config
	{
		uint64_t m_revision{ 1 }, m_task{ 30000 }, m_wait{ 2000 }, m_ttl{ 1000 }, m_verify{ 1500 }, m_stop{ 1000 }, m_lease{ 1200 }, m_renew{ 400 }, m_refresh{ 250 }, m_extra{ 2 }, m_retries{ 1 };
		bool valid() const;
	};

	PropertyValue observations(const ObservationBatch& batch, const std::string& object, const std::string& source);
	Result<Config> parseConfig(const std::string& json);

	struct Request
	{
		StepRequest m_step;
		std::string m_trace, m_authority;
		std::optional<Condition> m_goal;
		bool operator==(const Request&) const = default;
	};

	struct StepResult
	{
		std::string m_state, m_method, m_code, m_impact{ "NONE" }, m_carry, m_hint;
		uint64_t m_attempt{}, m_finished{};
		std::optional<VerificationReport> m_proof;
		std::string m_verified_step;
		uint64_t m_verified_world{}, m_after{}, m_deadline{};
		std::optional<Truth> m_goal;
		std::vector<Error> m_errors;
		_TyNames m_retained, m_isolated;
	};

	struct Record
	{
		uint64_t m_seq{}, m_now{}, m_attempt{}, m_command{};
		std::string m_type, m_trace, m_task, m_step, m_stage;
		_TyInfo m_payload;
	};

	struct Identity
	{
		InstanceHandle m_endpoint;
		std::string m_task, m_step, m_stage, m_role;
		uint64_t m_attempt{}, m_id{};
		bool operator==(const Identity&) const = default;
	};

	struct Command
	{
		Identity m_identity;
		DefinitionKey m_operation;
		_TyArgs m_args;
		std::string m_tool, m_object;
		uint64_t m_at{}, m_deadline{}, m_authority{};
		std::vector<Lease> m_leases;
		std::optional<ImpactKind> m_effect;
		bool operator==(const Command&) const = default;
	};

	struct Reply
	{
		Identity m_identity;
		uint64_t m_seq{}, m_sample{};
		std::string m_state, m_impact;
		bool m_still{};
		_TyArgs m_output;
		std::optional<ObservationBatch> m_batch;
		bool operator==(const Reply&) const = default;
	};

	struct StopAck
	{
		RegistryScope m_scope;
		uint64_t m_stop{}, m_sample{};
		std::string m_target;
		bool m_still{};
	};

	struct Events
	{
		std::string m_control;
		std::vector<Reply> m_replies;
		std::vector<StopAck> m_acks;
	};

	struct Authority
	{
		std::string m_ref, m_task, m_object;
		_TyNames m_operations, m_zones;
		uint64_t m_revision{};
	};

	// A single writer owns the ports. Only Runtime can initiate ordinary commands.
	class Ports
	{
		friend class Runtime;
		virtual bool assign(const Authority& grant) = 0;
		virtual Result<Unit> start(const Command& cmd) = 0;
		virtual void close(uint64_t now) = 0;
		virtual void cancel(const Identity& id) = 0;
		virtual void stop(uint64_t id, const _TyNames& targets, uint64_t now) = 0;
		virtual bool review(uint64_t id, const std::string& authority, bool takeover, uint64_t now) = 0;
		virtual bool reset(uint64_t id, const std::string& authority, uint64_t now) = 0;
		virtual Events poll(uint64_t now) = 0;
		virtual uint64_t wake() const = 0;
		virtual Authority authority() const = 0;
		virtual bool renewAllowed() const = 0;
		virtual void refresh(uint64_t now, bool held) = 0;
		virtual bool submit(const ObservationBatch& batch, uint64_t now) = 0;
		virtual WorldSnapshot snapshot(uint64_t now) = 0;
		virtual std::shared_ptr<const strategy::ResolutionPort> resolver() const = 0;
		virtual _TyQuery frame(uint64_t now) = 0;
		virtual ImpactToken invalidate(const Impact& impact, uint64_t now) = 0;
		virtual VerificationWindow open(const ImpactToken& token, uint64_t after, uint64_t deadline) = 0;
		virtual VerificationReport verify(const VerificationWindow& window, const Condition& post, const _TyBindings& args, uint64_t now) = 0;

	public:
		virtual ~Ports() = default;
	};

	class Runtime
	{
		using _TyKey = std::pair<std::string, std::string>;
		struct Entry
		{
			Request m_request;
			StepResult m_result;
		};
		struct Ticket
		{
			Command m_cmd;
			std::optional<Reply> m_last;
			bool m_closed{};
		};
		struct StageBudget
		{
			uint64_t m_attempts{}, m_samples{};
		};
		struct SkillBudget
		{
			uint64_t m_end{ UINT64_MAX }, m_wait{ UINT64_MAX };
			bool m_started{};
			std::unordered_map<std::string, StageBudget> m_stages;
		};
		struct TaskBudget
		{
			uint64_t m_end;
			std::string m_object;
			std::unordered_map<std::string, SkillBudget> m_skills;
		};

		Ports& m_ports;
		ResourceManager& m_resources;
		Config m_cfg;
		BindingProfile m_profile;
		std::shared_ptr<const CatalogSnapshot> m_catalog;
		std::map<_TyKey, Entry> m_history;
		std::unordered_map<std::string, TaskBudget> m_tasks;
		std::map<uint64_t, Ticket> m_commands;
		std::vector<Record> m_log;
		Entry* m_active{};
		std::optional<BoundStep> m_bound;
		std::optional<Lease> m_step, m_keep;
		std::optional<CarryView> m_carry;
		std::optional<ImpactToken> m_pending;
		std::optional<VerificationWindow> m_window;
		std::optional<ObservationBatch> m_batch;
		PropertyValue m_image;
		Authority m_auth;
		std::string m_stage, m_template, m_phase, m_control, m_root, m_read, m_resume;
		_TyNames m_targets, m_missing;
		uint64_t m_now{}, m_due{}, m_task_end{}, m_end{}, m_stage_end{}, m_wait_end{}, m_refresh{}, m_renew{}, m_started{}, m_next_id{}, m_inflight{}, m_image_id{}, m_stop_id{}, m_stop_end{}, m_stop_at{}, m_version{};
		size_t m_index{};
		bool m_latched{}, m_shutdown{}, m_canceled{}, m_sent{}, m_aux{}, m_blocked{}, m_contact{}, m_closed{};
		SkillBudget& obligation();
		StageBudget& stageBudget();
		std::string stageKey() const;
		void advance();
		void bind();
		void recheck();
		void stage();
		void observe();
		void evidence();
		void complete();
		void supervise();
		void recover();
		void transfer();
		void renew();
		void openWindow();
		void consume(const Reply& ev);
		void waitResource(uint64_t revision);
		void accept(const StopAck& ev);
		void fail(const std::string& code);
		void halt(const std::string& code);
		void finish(const std::string& state);
		void dispatch(const std::string& role);
		void audit(const std::string& type, const _TyInfo& info = {}, uint64_t id = 0);
		std::string gate(const Command& cmd, const _TyQuery& frame, const WorldSnapshot& view) const;
		bool allowed(const StepRequest& req) const;
		bool healthy(const _TyQuery& frame, const _TyRoles& roles) const;
		bool holds(const WorldSnapshot& view, const std::vector<Condition>& list) const;
		bool free(const WorldSnapshot& view) const;
		ResolutionContext context();
		const StepRequest& request() const;
		const SkillSpec& skill() const;
		const StrategySpec& method() const;
		const CombinationReport& binding() const;
		uint64_t next() const;

	public:
		Runtime(const Runtime& arg) = delete;
		Runtime& operator=(const Runtime& arg) = delete;
		Runtime(Ports& ports, ResourceManager& resources, const Config& cfg, const BindingProfile& profile, std::shared_ptr<const CatalogSnapshot> catalog, uint64_t now = 0);
		bool busy() const;
		bool stopping() const;
		bool resolved() const;
		bool assign(const Authority& grant);
		uint64_t wake() const;
		ResolutionContext capture();
		const Config& config() const;
		Authority authority() const;
		const _TyNames& isolated() const;
		bool closed() const;
		bool canSwitch() const;
		bool latched() const;
		uint64_t now() const;
		uint64_t stopId() const;
		const _TyNames& missing() const;
		const std::vector<Record>& log() const;
		const std::optional<CarryView>& carry() const;
		uint64_t samples(const std::string& task) const;
		const StepResult* get(const std::string& task, const std::string& step) const;

		void tick(uint64_t until);
		void stop();
		void shutdown();
		bool cancel(const std::string& task, const std::string& step);
		bool reset(uint64_t id, const std::string& authority);
		bool review(uint64_t id, const std::string& authority, bool takeover);
		Result<Unit> submit(const Request& req);
		Result<std::string> replay(const Command& cmd);
	};
}

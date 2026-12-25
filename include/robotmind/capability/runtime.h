#pragma once
#include <deque>
#include <robotmind/capability/resolver.h>

namespace robotmind
{
	enum class ChangeKind
	{
		ScopeChanged,
		Removed,
		Added,
		AvailabilityChanged,
		ReasonsChanged,
		EvidenceRefreshed,
		RegistryInvalidated,
		ResyncRequired
	};

	struct RegistryChange
	{
		ChangeKind m_kind;
		std::optional<InstanceKey> m_key;
		std::optional<Availability> m_before, m_after;
	};

	struct ChangeBatch
	{
		_TySnapshot m_before, m_after;
		uint64_t m_delivery_sequence{ 0 };
		std::vector<RegistryChange> m_changes;
	};

	struct ChangeFilter
	{
		std::string m_operation, m_provider, m_device;
		std::set<ChangeKind> m_kinds;
		bool m_evidence{ false };
	};

	struct Subscription
	{
		uint64_t m_token;
		_TySnapshot m_baseline;
	};

	using _TyObserver = std::function<void(const ChangeBatch&)>;

	class ChangePublisher
	{
		struct Listener
		{
			ChangeFilter m_filter;
			_TyObserver m_observer;
			uint64_t m_sequence{ 0 };
			bool m_resync{ false };
		};

		uint64_t m_next{ 0 };
		std::map<uint64_t, std::shared_ptr<Listener>> m_listeners;

	public:
		Subscription subscribe(const _TySnapshot& baseline, const ChangeFilter& filter, _TyObserver&& observer);
		void unsubscribe(uint64_t token);
		size_t publish(const _TySnapshot& before, const _TySnapshot& after);

		void clear()
		{
			m_listeners.clear();
		}
	};

	struct ProviderRef
	{
		RegistryScope m_scope;
		std::string m_id;
		uint64_t m_generation;
		uint64_t m_structure_revision;
	};

	class CapabilityRuntime
	{
		using _TyAction = std::function<Result<UpdateReceipt>()>;
		_TySession m_owner{ std::make_shared<ResolutionSession>() };
		SelectionPolicy m_policy;
		BodyManager& m_manager;
		CapabilityAssembler m_assembler;
		CapabilityRegistry m_registry;
		ChangePublisher m_publisher;
		_TyServices m_services;
		std::optional<AssemblyInput> m_input;
		ProviderPlan m_plan;
		std::optional<uint64_t> m_max_age;
		uint64_t m_now{ 0 };
		bool m_writing{ false };
		std::deque<_TyAction> m_queue;
		std::vector<Error> m_deferred_errors;
		Result<UpdateReceipt> perform(uint64_t now, _TyAction&& action);
		Result<UpdateReceipt> dispatch(uint64_t now, _TyAction&& action);
		Result<UpdateReceipt> install(const AssemblyInput& input, const ProviderPlan& plan, bool activate);
		Result<Unit> checkProvider(const ProviderRef& ref) const;
		UpdateReceipt refresh(bool accepted = false, bool force = false, AssessmentContext* captured = nullptr);

	public:
		explicit CapabilityRuntime(BodyManager& manager, const SelectionPolicy& policy = {}) : m_policy(policy), m_manager(manager), m_assembler(manager)
		{
		}

		_TySnapshot snapshot() const
		{
			return m_registry.snapshot();
		}

		AssessmentContext context() const
		{
			return m_assembler.context(m_services, m_now, m_max_age);
		}

		const std::vector<Error>& deferredErrors() const
		{
			return m_deferred_errors;
		}

		Result<UpdateReceipt> tick(uint64_t now);
		Result<UpdateReceipt> close(uint64_t now);
		Result<UpdateReceipt> recover(uint64_t now);
		Result<UpdateReceipt> deactivate(uint64_t now);
		Result<UpdateReceipt> setMaxAge(std::optional<uint64_t> age, uint64_t now);
		Result<UpdateReceipt> applyDeviceUpdate(const StateUpdate& update, uint64_t now);
		Result<UpdateReceipt> submitServiceState(const RegistryScope& scope, const std::string& id, const ServiceSnapshot& state, uint64_t now);
		Result<UpdateReceipt> activateAndAssemble(const AssemblyInput& input, const ProviderPlan& plan, uint64_t now);
		Result<UpdateReceipt> reload(const AssemblyInput& input, const ProviderPlan& plan, uint64_t now);
		Result<UpdateReceipt> withdrawProvider(const ProviderRef& ref, uint64_t now);
		Result<UpdateReceipt> replaceProvider(const ProviderRef& ref, const AssemblyInput& input, const ProviderPlan& single, uint64_t now);

		const SelectionPolicy& policy() const
		{
			return m_policy;
		}

		Result<ResolutionFrame> captureResolutionFrame(uint64_t now);
		Result<ResolutionReport> probe(const ResolutionRequest& req, uint64_t now);
		Result<ResolutionDecision> resolve(const ResolutionRequest& req, uint64_t now);
		Result<RevalidationReport> revalidate(const BindingProposal& proposal, uint64_t now);

		Result<_TySnapshot> read(uint64_t now);
		Result<RequestAssessment> evaluateRequest(const InstanceHandle& handle, const DefinitionKey& requirement, const std::vector<Argument>& args, uint64_t now);
		Subscription subscribe(const ChangeFilter& filter, _TyObserver&& observer);

		void unsubscribe(uint64_t token)
		{
			m_publisher.unsubscribe(token);
		}
	};
}

#pragma once
#include <robotmind/capability/assembler.h>
#include <tuple>

namespace robotmind
{
	enum class RegistryMode
	{
		Empty,
		Pending,
		Ready,
		Invalid,
		Closed
	};

	struct RegistryScope
	{
		uint64_t m_session{ 0 };
		BodyId m_body_id;
		uint64_t m_epoch{ 0 };
		std::string m_config;
		bool operator==(const RegistryScope&) const = default;
	};

	struct InstanceHandle
	{
		RegistryScope m_scope;
		InstanceKey m_key;
		bool operator==(const InstanceHandle&) const = default;
	};

	struct KeyOrder
	{
		bool operator()(const InstanceKey& a, const InstanceKey& b) const
		{
			return std::tie(a.m_body_id.m_value, a.m_epoch, a.m_provider_id, a.m_generation, a.m_export_id) < std::tie(b.m_body_id.m_value, b.m_epoch, b.m_provider_id, b.m_generation, b.m_export_id);
		}
	};
	enum class SourceKind
	{
		Device,
		Provider,
		Service
	};

	struct SourceKey
	{
		SourceKind m_kind;
		std::string m_id;
		uint64_t m_generation{ 0 };
		std::optional<DefinitionKey> m_contract;
		auto operator<=>(const SourceKey&) const = default;
		static SourceKey device(const DeviceId& id);
		static SourceKey provider(const std::string& id, uint64_t generation = 0);
		static SourceKey service(const std::string& id, std::optional<DefinitionKey> contract = {});
	};

	struct SourceStamp
	{
		uint64_t m_revision{ 0 };
		std::optional<uint64_t> m_sample;
		int m_state{ 0 };
		bool operator==(const SourceStamp&) const = default;
	};

	using _TyKeys = std::set<InstanceKey, KeyOrder>;
	using _TyDependencies = std::map<SourceKey, std::set<std::string>>;
	using _TyStamps = std::map<SourceKey, SourceStamp>;

	struct RegistryEntry
	{
		CapabilityInstance m_instance;
		Assessment m_assessment;
		_TyStamps m_evidence;
		uint64_t m_token{ 0 };
		std::optional<uint64_t> m_next_check;
	};

	using _TyEntries = std::map<InstanceKey, RegistryEntry, KeyOrder>;

	class DependencyIndex
	{
		std::map<InstanceKey, _TyDependencies, KeyOrder> m_forward;
		std::map<SourceKey, _TyKeys> m_reverse;

	public:
		Result<Unit> attach(const CapabilityInstance& instance);
		void detach(const InstanceKey& key);
		const _TyKeys& dependents(const SourceKey& source) const;
		const _TyDependencies& dependencies(const InstanceKey& key) const;
		bool verify(const _TyEntries& entries) const;
		size_t edgeCount(SourceKind kind) const;
	};

	struct QueryResult
	{
		RegistryScope m_scope;
		uint64_t m_revision{ 0 };
		size_t m_matched_count{ 0 };
		std::vector<InstanceHandle> m_items;
	};

	class RegistrySnapshot
	{
		friend class CapabilityRegistry;
		RegistryMode m_mode{ RegistryMode::Empty };
		RegistryScope m_scope;
		uint64_t m_revision{ 0 }, m_structure_revision{ 0 }, m_body_revision{ 0 }, m_published_at{ 0 };
		std::optional<Error> m_diagnostic;
		_TyEntries m_entries;
		DependencyIndex m_index;
		std::map<DefinitionKey, _TyKeys> m_definitions;
		std::map<std::string, uint64_t> m_providers;

	public:
		Result<Unit> readable() const;

		RegistryMode mode() const
		{
			return m_mode;
		}

		const RegistryScope& scope() const
		{
			return m_scope;
		}

		uint64_t revision() const
		{
			return m_revision;
		}

		uint64_t structureRevision() const
		{
			return m_structure_revision;
		}

		uint64_t observedBodyRevision() const
		{
			return m_body_revision;
		}

		uint64_t publishedAt() const
		{
			return m_published_at;
		}

		const std::optional<Error>& diagnostic() const
		{
			return m_diagnostic;
		}

		const _TyEntries& entries() const
		{
			return m_entries;
		}

		const DependencyIndex& index() const
		{
			return m_index;
		}

		const std::map<std::string, uint64_t>& providers() const
		{
			return m_providers;
		}

		Result<RegistryEntry> get(const InstanceHandle& handle) const;

		Result<RegistryEntry> explain(const InstanceHandle& handle) const
		{
			return get(handle);
		}

		Result<QueryResult> list(bool onlyAvailable = false) const;
		Result<QueryResult> find(const DefinitionKey& minimum, bool onlyAvailable = false) const;
		Result<_TyDependencies> dependencies(const InstanceHandle& handle) const;
		Result<std::vector<InstanceHandle>> dependents(const RegistryScope& scope, const SourceKey& source) const;
		bool verify() const;
	};

	using _TySnapshot = std::shared_ptr<const RegistrySnapshot>;

	struct UpdateReceipt
	{
		bool m_source_accepted{ false }, m_published{ false }, m_deferred{ false };
		RegistryMode m_mode{ RegistryMode::Empty };
		uint64_t m_before{ 0 }, m_after{ 0 };
		size_t m_affected{ 0 }, m_evaluated{ 0 }, m_expired{ 0 }, m_rebuilt{ 0 };
		std::vector<Error> m_diagnostics;
	};

	class ExpirySchedule
	{
		using _TyQueue = std::map<std::pair<uint64_t, uint64_t>, InstanceKey>;
		_TyQueue m_due;

	public:
		bool due(uint64_t now) const
		{
			return !m_due.empty() && m_due.begin()->first.first <= now;
		}

		void cancel(const RegistryEntry& entry);
		void schedule(RegistryEntry& entry, uint64_t now, std::optional<uint64_t> maxAge);
		size_t collect(uint64_t now, const _TyEntries& entries, _TyKeys& dirty);
	};

	class CapabilityRegistry
	{
		friend class CapabilityRuntime;
		friend struct RegistryTestAccess;
		_TySnapshot m_current{ std::make_shared<RegistrySnapshot>() };
		_TyStamps m_stamps;
		ExpirySchedule m_schedule;
		uint64_t m_token{ 0 };
		std::optional<uint64_t> m_age;
		UpdateReceipt publish(std::shared_ptr<RegistrySnapshot> next, UpdateReceipt receipt, bool structural, uint64_t now);
		UpdateReceipt reset(RegistryMode mode, const RegistryScope& scope, uint64_t now, std::optional<Error> error = {});
		UpdateReceipt synchronize(const AssessmentContext& ctx, const AssemblyReport* report, const std::string& replaceId, bool force = false);

	public:
		_TySnapshot snapshot() const
		{
			return m_current;
		}
	};

	RegistryScope scopeOf(const AssessmentContext& ctx);
}

#pragma once
#include <array>
#include <compare>
#include <memory>
#include <robotmind/core/types.h>
#include <set>

namespace robotmind::world
{
	enum class Truth
	{
		Unknown,
		False,
		True
	};
	using _TyPoint = std::array<double, 3>;
	using _TyRotation = std::array<double, 4>;
	using _TyNames = std::set<std::string>;

	struct Pose
	{
		_TyPoint m_xyz{};
		_TyRotation m_rotation{ 0, 0, 0, 1 };
		std::string m_frame;
		uint64_t m_calibration{ 1 };
		bool operator==(const Pose&) const = default;
	};

	struct WorldScope
	{
		uint64_t m_session{}, m_epoch{}, m_revision{};
		std::string m_body, m_config;
		auto operator<=>(const WorldScope&) const = default;
	};

	struct Zone
	{
		_TyPoint m_min{}, m_max{};
		std::string m_frame, m_surface;
		bool m_allowed{ true };
	};

	struct Edge
	{
		Pose m_transform;
		bool m_dynamic{};
	};

	struct Source
	{
		_TyNames m_channels;
		uint64_t m_generation{ 1 }, m_max_ttl{ 600 };
		double m_min_confidence{};
		bool m_primary{ true };
		std::string m_provider;
	};

	struct WorldConfig
	{
		uint64_t m_revision{ 1 }, m_calibration{ 1 }, m_max_gap{ 400 }, m_stable_min_ms{ 200 };
		double m_relative{ 0.002 }, m_angle{ 3.141592653589793 }, m_stable_max_m{ 0.005 };
		std::string m_object, m_frame;
		_TyNames m_surfaces, m_tools;
		std::map<std::string, Zone> m_zones;
		std::map<std::string, Edge> m_edges;
		std::map<std::string, Source> m_sources;
		std::map<std::string, double> m_tolerances;
	};

	// Body and object are implicit in this single-object scope. The qualifier is a zone, surface, frame or tool.
	struct FactKey
	{
		std::string m_symbol, m_id;
		auto operator<=>(const FactKey&) const = default;
	};
	using _TyValue = std::variant<std::monostate, bool, double, Pose>;

	struct Observation
	{
		FactKey m_key;
		_TyValue m_value;
		std::string m_unit, m_missing;
		bool operator==(const Observation&) const = default;
	};

	struct Round
	{
		std::string m_stream, m_track;
		uint64_t m_frame{};
		bool operator==(const Round&) const = default;
	};

	struct ObservationBatch
	{
		WorldScope m_scope;
		uint64_t m_seq{}, m_sample{}, m_ttl{};
		std::vector<Observation> m_items;
		std::optional<Round> m_round;
		double m_confidence{ 1 };
		bool m_aligned{ true };
		bool operator==(const ObservationBatch&) const = default;
	};

	struct Evidence
	{
		std::string m_source;
		uint64_t m_generation{}, m_seq{}, m_index{}, m_sample{}, m_until{};
		FactKey m_key;
		_TyValue m_value;
		std::string m_reason;
		std::optional<Round> m_round;
		bool operator==(const Evidence&) const = default;
	};

	struct Fact
	{
		_TyValue m_value;
		std::string m_reason{ "MISSING" };
		std::vector<Evidence> m_evidence;
		std::set<FactKey> m_dependencies;
		uint64_t m_revision{};
		std::optional<uint64_t> m_until;
		bool operator==(const Fact&) const = default;

		Truth truth() const;
		void include(const Fact& fact);
		void set(Truth value, const std::string& reason = {});
	};

	using _TyFacts = std::map<FactKey, Fact>;
	struct WorldSnapshot
	{
		WorldScope m_scope;
		uint64_t m_now{}, m_revision{};
		// Snapshots and the writer retain independent ownership across subsequent commits.
		std::shared_ptr<const WorldConfig> m_config;
		std::shared_ptr<const _TyFacts> m_facts;
		std::optional<uint64_t> m_next;
		const Fact& find(const FactKey& key) const&;
		Result<Fact> explain(const FactKey& key) const;
	};

	struct Change
	{
		FactKey m_key;
		uint64_t m_before{}, m_after{};
		std::string m_reason;
		bool m_recheck{};
		bool operator==(const Change&) const = default;
	};

	struct ChangeSet
	{
		WorldScope m_scope;
		uint64_t m_revision{};
		std::vector<Change> m_changes;
		bool operator==(const ChangeSet&) const = default;
	};

	struct Dependencies
	{
		WorldScope m_scope;
		std::map<FactKey, uint64_t> m_versions;
		std::optional<uint64_t> m_until;
	};
	struct DependencyReport
	{
		std::string m_status;
		std::vector<FactKey> m_keys;
	};

	struct EntityRef
	{
		std::string m_kind, m_id;
		bool operator==(const EntityRef&) const = default;
	};
	using _TyBindings = std::map<std::string, EntityRef>;
	struct Condition
	{
		std::string m_op, m_path, m_unit;
		std::vector<EntityRef> m_args;
		std::vector<Condition> m_children;
		double m_number{};
		std::map<std::string, std::string> m_parameters;
		bool operator==(const Condition&) const = default;
	};

	struct Explanation
	{
		std::string m_path, m_op, m_reason;
		Truth m_truth{};
		std::vector<Explanation> m_children;
		std::vector<EntityRef> m_args;
		std::vector<double> m_values;
		std::vector<Evidence> m_evidence;
	};

	struct Evaluation
	{
		uint64_t m_now{};
		Explanation m_root;
		Dependencies m_dependencies;
		_TyNames m_missing;
	};

	enum class ImpactKind
	{
		Grip,
		Move,
		Release
	};
	struct Impact
	{
		ImpactKind m_kind{};
		std::string m_attempt, m_command, m_tool;
		WorldScope m_scope;
	};
	struct ImpactToken
	{
		WorldScope m_scope;
		uint64_t m_id{};
		bool operator==(const ImpactToken&) const = default;
	};
	struct VerificationWindow
	{
		ImpactToken m_token;
		uint64_t m_after{}, m_deadline{};
		bool operator==(const VerificationWindow&) const = default;
	};
	struct VerificationReport
	{
		std::string m_status;
		Evaluation m_evaluation;
	};
}

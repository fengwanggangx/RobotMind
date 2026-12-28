#pragma once
#include <robotmind/capability/resolver.h>
#include <robotmind/ports/world.h>

namespace robotmind::strategy
{
	using world::_TyNames;
	using world::Condition;
	using _TyRoles = std::map<std::string, InstanceHandle>;
	using _TyClaims = std::map<std::string, Access>;

	struct SkillSpec
	{
		std::string m_id;
		uint64_t m_version{}, m_timeout{};
		std::map<std::string, std::string> m_parameters;
		std::vector<Condition> m_pre, m_hold, m_effects, m_post;
		_TyNames m_evidence;
	};

	struct Stage
	{
		std::string m_id, m_template, m_role, m_failure, m_frame_from;
		uint64_t m_timeout{};
	};

	struct StrategySpec
	{
		std::string m_id, m_skill, m_release;
		uint64_t m_version{}, m_skill_version{};
		uint32_t m_cost{};
		std::map<std::string, DefinitionKey> m_roles;
		_TyNames m_constraints, m_retain;
		std::vector<Condition> m_applicable;
		std::vector<Stage> m_stages;
	};

	struct EffectKey
	{
		std::string m_symbol;
		bool m_negative{};
		std::vector<std::string> m_signature;
		auto operator<=>(const EffectKey&) const = default;
	};

	struct SkillMatch
	{
		std::string m_id;
		std::vector<std::string> m_variables;
	};

	struct CatalogSnapshot
	{
		uint64_t m_skills_revision{}, m_strategies_revision{};
		std::map<std::string, SkillSpec> m_skills;
		std::map<std::string, StrategySpec> m_strategies;
		std::map<EffectKey, std::vector<SkillMatch>> m_index;
		std::map<std::string, std::vector<std::string>> m_methods;

		const std::vector<SkillMatch>& byEffect(const EffectKey& key) const;
		const std::vector<std::string>& forSkill(const std::string& id, uint64_t version) const;
	};

	struct Chain
	{
		std::string m_tool, m_device, m_arm, m_tcp, m_profile;
		double m_net{}, m_rated{}, m_combined{};
		world::_TyPoint m_offset{};
	};

	struct BindingProfile
	{
		RegistryScope m_scope;
		uint64_t m_revision{}, m_calibration{};
		std::string m_frame, m_camera, m_format, m_input, m_source;
		_TyNames m_coverage;
		world::_TyPoint m_min{}, m_max{}, m_base{};
		double m_reach{}, m_height{}, m_speed{}, m_open{}, m_close{};
		std::map<std::string, world::_TyPoint> m_targets;
		std::map<std::string, Chain> m_chains;
	};

	struct StepRequest
	{
		std::string m_id, m_task, m_step, m_skill;
		uint64_t m_version{}, m_deadline{};
		world::_TyBindings m_args;
		std::optional<world::EntityRef> m_destination;
		bool operator==(const StepRequest&) const = default;
	};

	struct Occupant
	{
		std::string m_owner, m_lease;
		Access m_access{ Access::Exclusive };
		uint64_t m_until{};
	};

	struct ResourceView
	{
		RegistryScope m_scope;
		uint64_t m_revision{}, m_until{};
		std::map<std::string, std::vector<Occupant>> m_records;
	};

	struct CarryView
	{
		std::string m_id, m_task, m_object, m_state, m_tool, m_tcp, m_lease;
		RegistryScope m_scope;
		uint64_t m_revision{}, m_calibration{}, m_until{};
		_TyRoles m_roles;
		_TyNames m_retained;
		bool operator==(const CarryView&) const = default;
	};

	struct ResolutionContext
	{
		ResolutionFrame m_frame;
		world::WorldSnapshot m_world;
		// Catalog is shared by consecutive read frames and retained step proposals.
		std::shared_ptr<const CatalogSnapshot> m_catalog;
		BindingProfile m_profile;
		ResourceView m_resources;
		std::optional<CarryView> m_carry;
		size_t m_budget{ 4096 };
	};

	struct DeferredInput
	{
		std::string m_producer, m_field, m_consumer;
		FieldType m_type{ FieldType::Frame };
	};

	struct CombinationReport
	{
		std::string m_strategy, m_release, m_status, m_tool, m_tcp, m_deciding;
		uint64_t m_skill_version{}, m_strategy_version{}, m_calibration{};
		uint32_t m_cost{};
		size_t m_rank{};
		_TyRoles m_roles, m_witness;
		std::map<std::string, DefinitionKey> m_versions;
		std::map<std::string, std::vector<Argument>> m_inputs;
		std::vector<DeferredInput> m_deferred;
		std::map<std::string, double> m_limits;
		std::map<std::string, CheckResult> m_checks;
		std::vector<std::string> m_failures, m_unknown, m_busy;
		std::vector<world::Evaluation> m_evaluations;
		world::Dependencies m_dependencies;
		_TyClaims m_acquire;
		_TyNames m_reuse, m_retain;
		uint64_t m_until{};
	};

	struct StrategyReport
	{
		std::string m_id, m_status, m_reason;
		RegistryScope m_scope;
		uint64_t m_now{}, m_registry_revision{}, m_world_revision{}, m_skills_revision{}, m_strategies_revision{}, m_profile_revision{}, m_resource_revision{};
		size_t m_nodes{};
		bool m_incomplete{};
		std::optional<size_t> m_selected;
		std::vector<CombinationReport> m_combinations;
	};

	struct BoundStep
	{
		StepRequest m_request;
		CombinationReport m_binding;
		std::shared_ptr<const CatalogSnapshot> m_catalog;
		std::optional<CarryView> m_carry;
		uint64_t m_created{}, m_profile_revision{}, m_registry_revision{}, m_structure_revision{}, m_resources_revision{};
	};

	struct Decision
	{
		StrategyReport m_report;
		std::optional<const BoundStep> m_bound;
	};

	struct RecheckReport
	{
		std::string m_status;
		std::vector<std::string> m_details;
	};

	Result<CatalogSnapshot> compileCatalog(const std::string& skills, const std::string& strategies);
	Result<BindingProfile> parseProfile(const std::string& json, const ResolutionFrame& frame);
	Result<StepRequest> parseStep(const std::string& json);

	class StrategyResolver
	{
	public:
		static Result<StrategyReport> probe(const StepRequest& req, const ResolutionContext& ctx);
		static Result<Decision> bind(const StepRequest& req, const ResolutionContext& ctx);
		static Result<RecheckReport> revalidate(const BoundStep& bound, const ResolutionContext& ctx);
	};
}

#include "../world/geometry.h"
#include <robotmind/strategy/resolver.h>

namespace robotmind::strategy
{
	namespace
	{
		using namespace world;

		void check(bool valid, const std::string& code, const std::string& path)
		{
			if (!valid)
			{
				throw Error(code, "Invalid strategy request or context", path);
			}
		}

		void validate(StepRequest& req, const ResolutionContext& ctx)
		{
			const WorldSnapshot& w = ctx.m_world;
			check(nullptr != ctx.m_frame.snapshot(), "SCOPE_CHANGED", "registry");
			const RegistrySnapshot& registry = *ctx.m_frame.snapshot();
			const RegistryScope& scope = registry.scope();
			check(nullptr != ctx.m_catalog && nullptr != w.m_config && nullptr != w.m_facts && ctx.m_frame.context().m_body.has_value(), "SCOPE_CHANGED", "context");
			check(!req.m_id.empty() && !req.m_step.empty() && !req.m_task.empty(), "INVALID_ARGUMENT", "ids");
			const auto mIter = ctx.m_catalog->m_skills.find(req.m_skill);
			check(ctx.m_catalog->m_skills.end() != mIter, "UNKNOWN_SKILL", "skill_id");
			const SkillSpec& skill = mIter->second;
			check(skill.m_version == req.m_version, "SKILL_VERSION_MISMATCH", "version");
			check(w.m_now < req.m_deadline, "DEADLINE_EXCEEDED", "deadline_ms");
			const WorldScope& s = w.m_scope;
			const WorldConfig& cfg = *w.m_config;
			check(RegistryMode::Ready == registry.mode() && scope == ctx.m_profile.m_scope && scope == ctx.m_resources.m_scope && scope.m_session == s.m_session && scope.m_body_id.m_value == s.m_body && scope.m_epoch == s.m_epoch && scope.m_config == s.m_config && s.m_revision == cfg.m_revision && ctx.m_frame.context().m_now == w.m_now, "SCOPE_CHANGED", "scope");
			if ("LocateObject" == req.m_skill)
			{
				req.m_args.try_emplace("r", EntityRef{ "Body", s.m_body });
			}
			check(skill.m_parameters.size() == req.m_args.size(), "INVALID_ARGUMENT", "args");
			for (const auto& [name, kind] : skill.m_parameters)
			{
				const auto arg = req.m_args.find(name);
				check(req.m_args.end() != arg && kind == arg->second.m_kind, "INVALID_ARGUMENT", "args." + name);
				const std::string& id = arg->second.m_id;
				check("Body" == kind ? s.m_body == id : "Object" == kind ? cfg.m_object == id
				                                    : "Surface" == kind  ? container::with(cfg.m_surfaces, id)
				                                                         : container::with(cfg.m_zones, id),
				    "ENTITY_MISMATCH", "args." + name);
			}
			bool pick = "PickUp" == req.m_skill;
			check(!pick || req.m_destination.has_value(), "DESTINATION_REQUIRED", "destination");
			if (req.m_destination.has_value())
			{
				check(pick && "Zone" == req.m_destination->m_kind && container::with(cfg.m_zones, req.m_destination->m_id), "INVALID_ARGUMENT", "destination");
			}
		}

		std::string device(const CapabilityInstance& instance, const std::string& role)
		{
			const auto& refs = instance.getDeviceRefs();
			const auto mIter = refs.find(role);
			return refs.end() == mIter ? "" : mIter->second.m_ref.m_device_id.m_value;
		}

		PropertyValue target(const Pose& pose, uint64_t now)
		{
			const _TyPoint& p = pose.m_xyz;
			const _TyRotation& r = pose.m_rotation;
			return { _TyValues{ { "frame_id", { pose.m_frame } }, { "sample_time_ms", { static_cast<int64_t>(now) } }, { "calibration_revision", { std::to_string(pose.m_calibration) } }, { "translation_m", { PropertyValue::_TyArray{ { p[0] }, { p[1] }, { p[2] } } } }, { "rotation_xyzw", { PropertyValue::_TyArray{ { r[0] }, { r[1] }, { r[2] }, { r[3] } } } } } };
		}

		struct EvaluationContext
		{
			const ResolutionContext& m_ctx;
			const StepRequest& m_req;
			const StrategySpec& m_spec;
			CombinationReport& m_out;

			void issue(const std::string& code, const std::string& key = "", CheckResult result = CheckResult::Fail)
			{
				std::string label = key.empty() ? code : code + ":" + key;
				m_out.m_checks[label] = result;
				if (CheckResult::Unknown == result)
				{
					m_out.m_unknown.push_back(label);
				}
				else
				{
					m_out.m_failures.push_back(code);
				}
			}

			void expire(const std::optional<uint64_t>& time)
			{
				if (time.has_value())
				{
					m_out.m_until = std::min(m_out.m_until, *time);
				}
			}

			const Fact& read(const FactKey& key)
			{
				const Fact& f = m_ctx.m_world.find(key);
				m_out.m_dependencies.m_versions[key] = f.m_revision;
				expire(f.m_until);
				return f;
			}

			void evaluateAll(const std::vector<Condition>& list, const _TyBindings& args, const std::string& code)
			{
				for (const auto& node : list)
				{
					Result<Evaluation> result = evaluate(node, args, m_ctx.m_world, {}, m_out.m_tool);
					if (!result.ok())
					{
						throw result.error();
					}
					Evaluation& evaluation = m_out.m_evaluations.emplace_back(std::move(result).value());
					const Dependencies& deps = evaluation.m_dependencies;
					expire(deps.m_until);
					m_out.m_dependencies.m_versions.insert(deps.m_versions.begin(), deps.m_versions.end());
					const Explanation& root = evaluation.m_root;
					if (Truth::Unknown == root.m_truth)
					{
						issue(root.m_op, root.m_reason, CheckResult::Unknown);
					}
					else if (Truth::False == root.m_truth)
					{
						issue(code, root.m_op);
					}
					else
					{
						m_out.m_checks[root.m_op] = CheckResult::Pass;
					}
				}
			}

			const CapabilityInstance& instance(const std::string& role) const
			{
				const InstanceHandle& handle = m_out.m_roles.at(role);
				return m_ctx.m_frame.snapshot()->entries().at(handle.m_key).m_instance;
			}

			void roleCheck(const std::string& role, const InstanceHandle& handle, const StrategySpec& spec, bool future)
			{
				const RegistryEntry& entry = m_ctx.m_frame.snapshot()->entries().at(handle.m_key);
				const CapabilityInstance& cap = entry.m_instance;
				const DefinitionKey& key = cap.getDefinitionKey();
				std::string label = future ? "release." + role : role;
				m_out.m_versions[label] = key;
				if (!key.supports(spec.m_roles.at(role)))
				{
					issue("VERSION_MISMATCH", label);
				}
				const Assessment& state = entry.m_assessment;
				for (const auto& reason : state.m_reasons)
				{
					m_out.m_checks[label + ":" + reason.m_id + ":" + reason.m_code] = Availability::Unknown == reason.m_status ? CheckResult::Unknown : Availability::Available == reason.m_status ? CheckResult::Pass
					                                                                                                                                                                               : CheckResult::Fail;
				}
				expire(state.m_valid_until);
				switch (state.m_status)
				{
				case Availability::Available:
					m_out.m_checks["health:" + label] = CheckResult::Pass;
					break;
				case Availability::Busy:
					if (!future)
					{
						m_out.m_busy.push_back(label);
					}
					break;
				case Availability::Unknown:
					issue("HEALTH_UNKNOWN", label, CheckResult::Unknown);
					break;
				default:
					issue("UNAVAILABLE", label);
					break;
				}
				if (future)
				{
					for (const auto& [id, mode] : cap.getResourceClaims())
					{
						const auto record = m_ctx.m_resources.m_records.find(id);
						if (m_ctx.m_resources.m_records.end() != record && std::any_of(record->second.begin(), record->second.end(), [mode](const Occupant& owner)
						{
							return Access::Exclusive == mode || Access::Exclusive == owner.m_access;
						}))
						{
							m_out.m_checks["release.resource_busy:" + id] = CheckResult::NotEvaluated;
						}
					}
					return;
				}
				for (const auto& [id, access] : cap.getResourceClaims())
				{
					Access& mode = m_out.m_acquire[id];
					mode = std::max(mode, access);
					if (container::with(spec.m_retain, role) && Access::Exclusive == access && std::string::npos != id.find("/device/"))
					{
						m_out.m_retain.insert(id);
					}
				}
			}

			void parameters(const std::string& name, const std::string& role, std::vector<Argument>&& args, bool future = false)
			{
				const StrategySpec& spec = future ? m_ctx.m_catalog->m_strategies.at(m_spec.m_release) : m_spec;
				const InstanceHandle& handle = (future ? m_out.m_witness : m_out.m_roles).at(role);
				ResolutionRequest req;
				req.m_request_id = m_req.m_id + "." + name;
				req.m_requirement.m_minimum = spec.m_roles.at(role);
				req.m_requirement.m_args = std::move(args);
				req.m_options.m_required = handle;
				Result<ResolutionReport> report = CapabilityResolver::probe(m_ctx.m_frame, req, {});
				bool matched = false;
				if (report.ok())
				{
					for (const auto& candidate : report.value().m_candidates)
					{
						if (handle == candidate.m_handle)
						{
							matched = candidate.m_eligible || (!candidate.m_blocked && (candidate.m_busy || candidate.m_unknown));
							for (const auto& info : candidate.m_issues)
							{
								m_out.m_checks[name + ":" + info.m_error.m_code] = candidate.m_unknown ? CheckResult::Unknown : CheckResult::Fail;
							}
							break;
						}
					}
				}
				if (!matched)
				{
					issue("INVALID_ARGUMENT", name);
				}
				else
				{
					m_out.m_checks["inputs:" + name] = CheckResult::Pass;
				}
				m_out.m_inputs.emplace(name, std::move(req.m_requirement.m_args));
			}

			void perception(bool future)
			{
				const BindingProfile& p = m_ctx.m_profile;
				const WorldConfig& cfg = *m_ctx.m_world.m_config;
				const _TyRoles& roles = future ? m_out.m_witness : m_out.m_roles;
				const _TyEntries& entries = m_ctx.m_frame.snapshot()->entries();
				const CapabilityInstance& camera = entries.at(roles.at("capture").m_key).m_instance;
				const CapabilityInstance& vision = entries.at(roles.at("observe").m_key).m_instance;
				const CapabilityDefinition& capture = camera.getDefinition();
				const CapabilityDefinition& observe = vision.getDefinition();
				std::string prefix = future ? "release." : "";
				const auto& outputs = capture.getOutputs();
				const auto& inputs = observe.getInputs();
				if (inputs.size() > 3 && std::any_of(inputs.begin() + 3, inputs.end(), [](const ParameterSpec& param)
				{
					return param.m_required && !param.m_default.has_value();
				}))
				{
					issue("INVALID_ARGUMENT", prefix + "observe");
				}
				if (p.m_format != p.m_input || p.m_camera != device(camera, "camera") || cfg.m_calibration != p.m_calibration || cfg.m_frame != p.m_frame || outputs.empty() || inputs.size() < 3 || "frame" != outputs.front().m_name || "frame" != inputs.front().m_name || FieldType::Frame != outputs.front().m_type || FieldType::Frame != inputs.front().m_type || "object_id" != inputs[1].m_name || FieldType::String != inputs[1].m_type || "predicates" != inputs[2].m_name || FieldType::Names != inputs[2].m_type || Effect::ReadOnly != observe.getExecutionTraits().m_effect || Effect::ReadOnly != capture.getExecutionTraits().m_effect)
				{
					issue("FRAME_MISMATCH");
				}
				parameters(prefix + "capture", "capture", { { "format", { p.m_format }, "" } }, future);
				m_out.m_deferred.push_back({ prefix + "capture", "frame", prefix + "observe" });
				_TyNames channels{ "identity", "pose" };
				if ("LocateObject" != m_req.m_skill)
				{
					channels.insert({ "support", "occupied", "engaged", "toolPose" });
				}
				const auto source = cfg.m_sources.find(p.m_source);
				if (cfg.m_sources.end() != source && !source->second.m_provider.empty())
				{
					const auto& providers = m_ctx.m_frame.snapshot()->providers();
					const auto provider = providers.find(source->second.m_provider);
					if (providers.end() == provider || provider->second != source->second.m_generation)
					{
						issue("EVIDENCE_UNSUPPORTED", p.m_source);
					}
				}
				PropertyValue::_TyArray predicates;
				for (const auto& channel : channels)
				{
					if (cfg.m_sources.end() == source || !source->second.m_primary || !container::with(source->second.m_channels, channel))
					{
						issue("EVIDENCE_UNSUPPORTED", channel);
					}
					predicates.push_back({ channel });
				}
				if (p.m_coverage.empty() || ("PickUp" == m_req.m_skill && !container::with(p.m_coverage, m_req.m_args.at("s").m_id)))
				{
					issue("EVIDENCE_UNSUPPORTED", "source");
				}
				m_out.m_inputs[prefix + "observe"] = { { "object_id", { cfg.m_object }, "" }, { "predicates", { std::move(predicates) }, "" } };
			}

			void resources()
			{
				const ResourceView& view = m_ctx.m_resources;
				uint64_t now = m_ctx.m_world.m_now;
				expire(view.m_until);
				if (view.m_until <= now)
				{
					issue("RESOURCE_UNKNOWN", "expired", CheckResult::Unknown);
				}
				const CarryView* carry = "PlaceObject" == m_req.m_skill && m_ctx.m_carry.has_value() ? &*m_ctx.m_carry : nullptr;
				for (const auto& [id, mode] : m_out.m_acquire)
				{
					const auto record = view.m_records.find(id);
					if (view.m_records.end() == record)
					{
						issue("RESOURCE_UNKNOWN", id, CheckResult::Unknown);
						continue;
					}
					for (const auto& owner : record->second)
					{
						if (now >= owner.m_until)
						{
							issue("RESOURCE_UNKNOWN", id, CheckResult::Unknown);
							continue;
						}
						expire(owner.m_until);
						if (nullptr != carry && Access::Exclusive == mode && std::string::npos != id.find("/device/") && container::with(carry->m_retained, id) && carry->m_lease == owner.m_lease && carry->m_id == owner.m_owner && Access::Exclusive == owner.m_access)
						{
							m_out.m_reuse.insert(id);
						}
						else if (Access::Exclusive == mode || Access::Exclusive == owner.m_access)
						{
							m_out.m_busy.push_back(id);
						}
					}
				}
				if (nullptr != carry)
				{
					if (2 != carry->m_retained.size() || std::any_of(carry->m_retained.begin(), carry->m_retained.end(), [&](const std::string& id)
					{
						return !container::with(m_out.m_acquire, id) || (container::with(view.m_records, id) && !container::with(m_out.m_reuse, id));
					}))
					{
						issue("CARRY_MISMATCH", "lease");
					}
					for (const auto& id : m_out.m_reuse)
					{
						m_out.m_acquire.erase(id);
					}
				}
			}

			void geometry(const Chain& chain, const std::string& zone, bool pick)
			{
				const BindingProfile& p = m_ctx.m_profile;
				const WorldSnapshot& w = m_ctx.m_world;
				const Zone& dest = w.m_config->m_zones.at(zone);
				if (!dest.m_allowed)
				{
					issue("PLACEMENT_DENIED");
				}
				if (!container::with(p.m_coverage, zone))
				{
					issue("EVIDENCE_UNSUPPORTED", zone);
				}
				if (!container::with(p.m_targets, zone))
				{
					issue("UNREACHABLE", zone);
					return;
				}
				Pose end{ p.m_targets.at(zone), { 0, 0, 0, 1 }, p.m_frame, p.m_calibration };
				Pose origin{ {}, { 0, 0, 0, 1 }, dest.m_frame, p.m_calibration };
				while (origin.m_frame != p.m_frame)
				{
					const auto edge = w.m_config->m_edges.find(origin.m_frame);
					if (w.m_config->m_edges.end() == edge || w.m_config->m_frame != p.m_frame)
					{
						issue("FRAME_MISMATCH", zone);
						return;
					}
					if (edge->second.m_dynamic)
					{
						const Fact& transform = read({ "transform", origin.m_frame });
						const Pose* pose = std::get_if<Pose>(&transform.m_value);
						if (nullptr == pose)
						{
							issue("TRANSFORM_UNKNOWN", origin.m_frame, CheckResult::Unknown);
							return;
						}
						origin = compose(*pose, origin);
					}
					else
					{
						origin = compose(edge->second.m_transform, origin);
					}
				}
				Pose local = relative(origin, end);
				for (size_t i = 0; i < 3; ++i)
				{
					if (local.m_xyz[i] < dest.m_min[i] || local.m_xyz[i] > dest.m_max[i])
					{
						issue("UNREACHABLE", zone);
					}
				}
				auto point = [&](const std::string& stage, Pose pose, bool raised)
				{
					pose = compose(pose, Pose{ chain.m_offset });
					if (raised)
					{
						pose.m_xyz[2] += p.m_height;
					}
					for (size_t i = 0; i < 3; ++i)
					{
						pose.m_xyz[i] -= p.m_base[i];
					}
					pose.m_frame = "base_link";
					const _TyPoint& xyz = pose.m_xyz;
					bool valid = std::hypot(xyz[0], xyz[1], xyz[2]) <= p.m_reach;
					for (size_t i = 0; i < 3; ++i)
					{
						valid = valid && p.m_min[i] <= xyz[i] && xyz[i] <= p.m_max[i];
					}
					if (!valid)
					{
						issue("UNREACHABLE", stage);
					}
					parameters(stage, "move", { { "target", target(pose, w.m_now), "" }, { "speed_m_s", { p.m_speed }, "m/s" }, { "tcp_id", { chain.m_tcp }, "" } });
				};
				if (pick)
				{
					const Fact& fact = read({ "pose" });
					const Pose* pose = std::get_if<Pose>(&fact.m_value);
					if (nullptr == pose)
					{
						issue("TRANSFORM_UNKNOWN", "pose", CheckResult::Unknown);
					}
					else
					{
						point("pre_grasp", *pose, true);
						point("approach", *pose, false);
						point("lift", *pose, true);
					}
				}
				point("transfer", end, true);
				point("lower", end, false);
				point("retreat", end, true);
			}

			void manipulation()
			{
				const BindingProfile& p = m_ctx.m_profile;
				const WorldSnapshot& w = m_ctx.m_world;
				bool pick = "PickUp" == m_req.m_skill;
				bool jaw = container::with(m_spec.m_roles, "open");
				std::string grip = jaw ? "close" : "on", release = jaw ? "open" : "off", type = jaw ? "jaw" : "cup";
				const CapabilityInstance& tool = instance(pick ? grip : release);
				const CapabilityInstance& arm = instance("move");
				std::string id = device(tool, type);
				const auto chainIter = p.m_chains.find(id);
				if (p.m_chains.end() == chainIter)
				{
					issue("TCP_MISSING", id);
					return;
				}
				const Chain& c = chainIter->second;
				m_out.m_tool = c.m_tool;
				m_out.m_tcp = c.m_tcp;
				if (c.m_tcp.empty() || !container::with(w.m_config->m_tools, c.m_tool))
				{
					issue("TCP_MISSING", id);
				}
				const Body& body = *m_ctx.m_frame.context().m_body;
				Result<std::vector<NodeId>> path = body.getDevicePath(DeviceId{ id });
				if (c.m_arm != device(arm, "arm") || !path.ok() || !container::with(path.value(), arm.getDeviceRefs().at("arm").m_node))
				{
					issue("CHAIN_MISMATCH", id);
				}
				const CapabilityInstance* grasp = &tool;
				const _TyEntries& entries = m_ctx.m_frame.snapshot()->entries();
				if (pick)
				{
					const CapabilityInstance& other = entries.at(m_out.m_witness.at(release).m_key).m_instance;
					if (id != device(other, type) || other.getProviderRef() != tool.getProviderRef() || 2 != m_out.m_retain.size())
					{
						issue("TOOL_MISMATCH", id);
					}
					if (m_ctx.m_carry.has_value() && "CLEARED" != m_ctx.m_carry->m_state)
					{
						issue("CARRY_UNCERTAIN");
					}
				}
				else
				{
					if (!m_ctx.m_carry.has_value() || "CLEARED" == m_ctx.m_carry->m_state)
					{
						issue("CARRY_REQUIRED");
						return;
					}
					const CarryView& carry = *m_ctx.m_carry;
					expire(carry.m_until);
					if ("HELD" != carry.m_state || w.m_now >= carry.m_until)
					{
						issue("CARRY_UNCERTAIN");
						return;
					}
					if (carry.m_id.empty() || carry.m_lease.empty() || carry.m_task != m_req.m_task || carry.m_object != w.m_config->m_object || carry.m_scope != p.m_scope || carry.m_tcp != c.m_tcp || carry.m_tool != c.m_tool || carry.m_calibration != p.m_calibration)
					{
						issue("CARRY_MISMATCH");
						return;
					}
					for (const std::string& role : std::vector<std::string>{ "move", release, grip })
					{
						const auto mIter = carry.m_roles.find(role);
						if (carry.m_roles.end() == mIter || p.m_scope != mIter->second.m_scope || !container::with(entries, mIter->second.m_key) || (role != grip && m_out.m_roles.at(role) != mIter->second))
						{
							issue("REQUIRED_BINDING_LOST", role);
							return;
						}
					}
					const RegistryEntry& original = entries.at(carry.m_roles.at(grip).m_key);
					grasp = &original.m_instance;
					expire(original.m_assessment.m_valid_until);
					if (Availability::Available != original.m_assessment.m_status || id != device(*grasp, type) || grasp->getProviderRef() != tool.getProviderRef() || grasp->getDefinitionKey().m_name != (jaw ? "jaw.close" : "vacuum.on"))
					{
						issue("REQUIRED_BINDING_LOST", grip);
					}
				}
				auto rating = [&](const CapabilityInstance& cap)
				{
					const auto& limits = cap.getLimits();
					const auto mIter = limits.find("rated_payload_kg");
					if (limits.end() == mIter || !mIter->second.m_known || !mIter->second.m_range.m_max.has_value())
					{
						issue("LIMIT_MISSING", "rated_payload_kg");
						return 0.0;
					}
					return *mIter->second.m_range.m_max;
				};
				double armLimit = rating(arm), toolLimit = rating(*grasp);
				double limit = std::min({ armLimit, toolLimit, c.m_net, c.m_rated, c.m_combined });
				m_out.m_limits = { { "arm_kg", armLimit }, { "tool_kg", toolLimit }, { "net_kg", c.m_net }, { "rated_kg", c.m_rated }, { "combined_kg", c.m_combined }, { "limit_kg", limit } };
				if (0 >= limit)
				{
					issue("LIMIT_MISSING");
				}
				const double* mass = std::get_if<double>(&read({ "Mass" }).m_value);
				if (nullptr == mass)
				{
					issue("Mass", "kg", CheckResult::Unknown);
				}
				else
				{
					m_out.m_limits["mass_kg"] = *mass;
					if (*mass > limit)
					{
						issue("OUT_OF_RANGE", "Mass");
					}
				}
				if (jaw)
				{
					parameters("open", "open", { { "target_opening_m", { p.m_open }, "m" } });
					if (pick)
					{
						parameters("close", "close", { { "target_opening_m", { p.m_close }, "m" } });
						const double* width = std::get_if<double>(&read({ "Width" }).m_value);
						if (nullptr == width)
						{
							issue("Width", "m", CheckResult::Unknown);
						}
						else
						{
							m_out.m_limits["width_m"] = *width;
							for (const std::string& role : std::vector<std::string>{ "open", "close" })
							{
								Result<EffectiveLimit> result = instance(role).getLimit("opening_m");
								if (!result.ok() || !result.value().m_known)
								{
									issue("LIMIT_MISSING", role);
									continue;
								}
								const Range& range = result.value().m_range;
								if (range.below(*width) || range.above(*width) || p.m_close > *width || p.m_open < *width)
								{
									issue("OUT_OF_RANGE", "Width");
								}
							}
						}
					}
				}
				else
				{
					if (pick)
					{
						parameters("on", "on", { { "profile_id", { c.m_profile }, "" } });
					}
					parameters("off", "off", { { "profile_id", { c.m_profile }, "" } }, pick);
				}
				geometry(c, pick ? m_req.m_destination->m_id : m_req.m_args.at("z").m_id, pick);
			}

			void run()
			{
				for (const auto& [role, handle] : m_out.m_roles)
				{
					roleCheck(role, handle, m_spec, false);
				}
				if (!m_spec.m_release.empty())
				{
					const StrategySpec& release = m_ctx.m_catalog->m_strategies.at(m_spec.m_release);
					for (const auto& [role, handle] : m_out.m_witness)
					{
						roleCheck(role, handle, release, true);
					}
				}
				perception(false);
				if (!m_spec.m_release.empty())
				{
					perception(true);
					const SkillSpec& place = m_ctx.m_catalog->m_skills.at("PlaceObject");
					_TyBindings args = m_req.m_args;
					args.erase("s");
					args["z"] = *m_req.m_destination;
					evaluateAll(place.m_hold, args, "PLACEMENT_DENIED");
				}
				if ("LocateObject" != m_req.m_skill)
				{
					manipulation();
				}
				const SkillSpec& skill = m_ctx.m_catalog->m_skills.at(m_req.m_skill);
				evaluateAll(skill.m_pre, m_req.m_args, "PRECONDITION_FAILED");
				evaluateAll(skill.m_hold, m_req.m_args, "HOLD_FAILED");
				evaluateAll(m_spec.m_applicable, m_req.m_args, "UNSUITABLE");
				resources();
				if (!m_spec.m_release.empty() && (container::with(m_out.m_failures, "UNREACHABLE") || container::with(m_out.m_failures, "TOOL_MISMATCH") || container::with(m_out.m_failures, "PLACEMENT_DENIED") || container::with(m_out.m_failures, "EVIDENCE_UNSUPPORTED")))
				{
					issue("NO_RELEASE_PATH");
				}
				if (m_out.m_until <= m_ctx.m_world.m_now)
				{
					issue("STALE", "validity", CheckResult::Unknown);
				}
				m_out.m_dependencies.m_until = m_out.m_until;
				m_out.m_status = !m_out.m_failures.empty() ? "REJECTED" : !m_out.m_unknown.empty() ? "NEED_OBSERVATION"
				                                                      : !m_out.m_busy.empty()      ? "WAIT_RESOURCE"
				                                                                                   : "ELIGIBLE";
			}
		};

		bool roleOrder(const _TyRoles& a, const _TyRoles& b)
		{
			return std::lexicographical_compare(a.begin(), a.end(), b.begin(), b.end(), [](const auto& left, const auto& right)
			{
				return KeyOrder{}(left.second.m_key, right.second.m_key);
			});
		}

		void decide(StrategyReport& report)
		{
			if (report.m_incomplete)
			{
				report.m_status = "SEARCH_LIMIT";
				return;
			}
			auto& rows = report.m_combinations;
			std::vector<size_t> order;
			bool busy = false, unknown = false;
			_TyNames failures;
			for (size_t i = 0; i < rows.size(); ++i)
			{
				const CombinationReport& row = rows[i];
				if ("ELIGIBLE" == row.m_status)
				{
					order.push_back(i);
				}
				busy = busy || "WAIT_RESOURCE" == row.m_status;
				unknown = unknown || "NEED_OBSERVATION" == row.m_status;
				failures.insert(row.m_failures.begin(), row.m_failures.end());
			}
			if (order.empty())
			{
				report.m_status = busy ? "WAIT_RESOURCE" : unknown ? "NEED_OBSERVATION"
				                                                   : "NO_COMPATIBLE_BINDING";
				if (!busy && !unknown)
				{
					for (const char* code : { "CARRY_REQUIRED", "CARRY_UNCERTAIN", "REQUIRED_BINDING_LOST", "CARRY_MISMATCH", "VERSION_MISMATCH", "UNAVAILABLE", "CHAIN_MISMATCH", "TOOL_MISMATCH", "TCP_MISSING", "FRAME_MISMATCH", "HOLD_FAILED", "PRECONDITION_FAILED", "UNSUITABLE", "LIMIT_MISSING", "OUT_OF_RANGE", "UNREACHABLE", "PLACEMENT_DENIED", "NO_RELEASE_PATH", "EVIDENCE_UNSUPPORTED", "INVALID_ARGUMENT", "NO_CAPABILITY" })
					{
						if (container::with(failures, std::string(code)))
						{
							report.m_reason = code;
							break;
						}
					}
				}
				return;
			}
			std::sort(order.begin(), order.end(), [&](size_t left, size_t right)
			{
				const CombinationReport& a = rows[left];
				const CombinationReport& b = rows[right];
				if (a.m_cost != b.m_cost)
				{
					return a.m_cost < b.m_cost;
				}
				if (a.m_strategy != b.m_strategy)
				{
					return a.m_strategy < b.m_strategy;
				}
				if (a.m_roles != b.m_roles)
				{
					return roleOrder(a.m_roles, b.m_roles);
				}
				return roleOrder(a.m_witness, b.m_witness);
			});
			report.m_status = "SELECTED";
			report.m_selected = order.front();
			for (size_t i = 0; i < order.size(); ++i)
			{
				CombinationReport& a = rows[order[i]];
				a.m_rank = i + 1;
				const CombinationReport& b = rows[order[0 == i && order.size() > 1 ? 1 : 0]];
				a.m_deciding = 1 == order.size() ? "only" : a.m_cost != b.m_cost       ? "cost"
				                                        : a.m_strategy != b.m_strategy ? "strategy_id"
				                                                                       : "instance";
			}
		}

		struct Search
		{
			const StepRequest& m_req;
			const ResolutionContext& m_ctx;
			const CombinationReport* m_original;
			StrategyReport& m_report;
			struct Slot
			{
				std::string m_role;
				bool m_future;
				std::vector<InstanceHandle> m_options;
			};

			void expand(const StrategySpec& spec, const std::vector<Slot>& slots, size_t index, CombinationReport& current)
			{
				if (index == slots.size())
				{
					CombinationReport& out = m_report.m_combinations.emplace_back(current);
					if (!spec.m_release.empty())
					{
						for (const auto& [role, key] : m_ctx.m_catalog->m_strategies.at(spec.m_release).m_roles)
						{
							if (!container::with(out.m_witness, role))
							{
								out.m_witness[role] = out.m_roles.at(role);
							}
						}
					}
					EvaluationContext{ m_ctx, m_req, spec, out }.run();
					return;
				}
				const Slot& slot = slots[index];
				for (const auto& option : slot.m_options)
				{
					if (m_report.m_nodes >= m_ctx.m_budget)
					{
						m_report.m_incomplete = true;
						return;
					}
					++m_report.m_nodes;
					_TyRoles& roles = slot.m_future ? current.m_witness : current.m_roles;
					roles[slot.m_role] = option;
					expand(spec, slots, index + 1, current);
					if (m_report.m_incomplete)
					{
						return;
					}
				}
			}

			void enumerate(const StrategySpec& spec)
			{
				CombinationReport row;
				row.m_strategy = spec.m_id;
				row.m_skill_version = spec.m_skill_version;
				row.m_strategy_version = spec.m_version;
				row.m_calibration = m_ctx.m_profile.m_calibration;
				row.m_release = spec.m_release;
				row.m_cost = spec.m_cost;
				row.m_dependencies.m_scope = m_ctx.m_world.m_scope;
				row.m_until = m_req.m_deadline;
				std::vector<Slot> slots;
				auto append = [&](const StrategySpec& method, bool future)
				{
					for (const auto& [role, minimum] : method.m_roles)
					{
						if (future && ("move" == role || "open" == role))
						{
							continue;
						}
						Slot slot{ role, future, {} };
						for (const auto& [key, entry] : m_ctx.m_frame.snapshot()->entries())
						{
							if (minimum.m_name != entry.m_instance.getDefinitionKey().m_name)
							{
								continue;
							}
							InstanceHandle handle{ m_report.m_scope, key };
							if (nullptr != m_original)
							{
								const _TyRoles& pinned = future ? m_original->m_witness : m_original->m_roles;
								if (!container::with(pinned, role) || handle != pinned.at(role))
								{
									continue;
								}
							}
							slot.m_options.push_back(std::move(handle));
						}
						if (slot.m_options.empty())
						{
							row.m_failures.push_back(future ? "NO_RELEASE_PATH" : "NO_CAPABILITY");
							row.m_checks["missing:" + role] = CheckResult::Fail;
						}
						slots.push_back(std::move(slot));
					}
				};
				append(spec, false);
				if (!spec.m_release.empty() && row.m_failures.empty())
				{
					append(m_ctx.m_catalog->m_strategies.at(spec.m_release), true);
				}
				if (!row.m_failures.empty())
				{
					row.m_status = "REJECTED";
					m_report.m_combinations.push_back(std::move(row));
					return;
				}
				expand(spec, slots, 0, row);
			}
		};

		Result<StrategyReport> resolve(StepRequest req, const ResolutionContext& ctx, const CombinationReport* original)
		{
			try
			{
				validate(req, ctx);
				StrategyReport report;
				report.m_id = req.m_id;
				report.m_scope = ctx.m_frame.snapshot()->scope();
				report.m_now = ctx.m_world.m_now;
				report.m_registry_revision = ctx.m_frame.snapshot()->revision();
				report.m_world_revision = ctx.m_world.m_revision;
				report.m_skills_revision = ctx.m_catalog->m_skills_revision;
				report.m_strategies_revision = ctx.m_catalog->m_strategies_revision;
				report.m_profile_revision = ctx.m_profile.m_revision;
				report.m_resource_revision = ctx.m_resources.m_revision;
				Search search{ req, ctx, original, report };
				for (const auto& id : ctx.m_catalog->forSkill(req.m_skill, req.m_version))
				{
					if (nullptr == original || id == original->m_strategy)
					{
						search.enumerate(ctx.m_catalog->m_strategies.at(id));
					}
					if (report.m_incomplete)
					{
						break;
					}
				}
				decide(report);
				if ("PlaceObject" == req.m_skill && ctx.m_carry.has_value() && "HELD" == ctx.m_carry->m_state && "NO_COMPATIBLE_BINDING" == report.m_status)
				{
					const _TyEntries& entries = ctx.m_frame.snapshot()->entries();
					for (const auto& [role, handle] : ctx.m_carry->m_roles)
					{
						if ("capture" == role || "observe" == role)
						{
							continue;
						}
						const auto mIter = entries.find(handle.m_key);
						if (entries.end() == mIter || Availability::Unavailable == mIter->second.m_assessment.m_status)
						{
							report.m_reason = "REQUIRED_BINDING_LOST";
							break;
						}
					}
				}
				return report;
			}
			catch (const Error& err)
			{
				return err;
			}
		}
	}

	Result<StrategyReport> StrategyResolver::probe(const StepRequest& req, const ResolutionContext& ctx)
	{
		return resolve(req, ctx, nullptr);
	}

	Result<Decision> StrategyResolver::bind(const StepRequest& req, const ResolutionContext& ctx)
	{
		Result<StrategyReport> result = probe(req, ctx);
		if (!result.ok())
		{
			return result.error();
		}
		Decision out{ std::move(result).value(), {} };
		const StrategyReport& report = out.m_report;
		if (report.m_selected.has_value())
		{
			out.m_bound.emplace(req, report.m_combinations.at(*report.m_selected), ctx.m_catalog, ctx.m_carry, report.m_now, ctx.m_profile.m_revision, report.m_registry_revision, ctx.m_frame.snapshot()->structureRevision(), ctx.m_resources.m_revision);
		}
		return out;
	}

	Result<RecheckReport> StrategyResolver::revalidate(const BoundStep& bound, const ResolutionContext& ctx)
	{
		const CombinationReport& original = bound.m_binding;
		const WorldSnapshot& w = ctx.m_world;
		if (bound.m_created > w.m_now || original.m_dependencies.m_scope != w.m_scope || bound.m_catalog != ctx.m_catalog || bound.m_profile_revision != ctx.m_profile.m_revision || nullptr == w.m_facts)
		{
			return RecheckReport{ "SCOPE_CHANGED", {} };
		}
		if (w.m_now >= original.m_until)
		{
			return RecheckReport{ "EXPIRED", {} };
		}
		if (ctx.m_carry != bound.m_carry)
		{
			return RecheckReport{ "CARRY_MISMATCH", {} };
		}
		RecheckReport out;
		for (const auto& [key, version] : original.m_dependencies.m_versions)
		{
			if (version != w.find(key).m_revision)
			{
				out.m_details.push_back(key.m_symbol + ":" + key.m_id);
			}
		}
		if (!out.m_details.empty())
		{
			out.m_status = "DEPENDENCY_CHANGED";
			return out;
		}
		Result<StrategyReport> report = resolve(bound.m_request, ctx, &original);
		if (!report.ok())
		{
			return RecheckReport{ report.error().m_code, { report.error().m_path } };
		}
		const StrategyReport& current = report.value();
		if (current.m_selected.has_value())
		{
			const CombinationReport& refreshed = current.m_combinations.at(*current.m_selected);
			if (original.m_tcp != refreshed.m_tcp || original.m_calibration != refreshed.m_calibration || original.m_versions != refreshed.m_versions || original.m_acquire != refreshed.m_acquire || original.m_reuse != refreshed.m_reuse || original.m_retain != refreshed.m_retain)
			{
				return RecheckReport{ "REQUIRED_BINDING_LOST", { "binding" } };
			}
			return RecheckReport{ "VALID", {} };
		}
		out.m_status = "NO_COMPATIBLE_BINDING" == current.m_status ? "REQUIRED_BINDING_LOST" : current.m_status;
		for (const auto& row : current.m_combinations)
		{
			for (const auto* list : { &row.m_failures, &row.m_unknown, &row.m_busy })
			{
				out.m_details.insert(out.m_details.end(), list->begin(), list->end());
			}
		}
		return out;
	}
}

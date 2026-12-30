#include "worldJson.h"
#include <rapidjson/stringbuffer.h>
#include <rapidjson/writer.h>
#include <robotmind/capability/resolver.h>
#include <robotmind/strategy/resolver.h>

namespace robotmind::strategy
{
	using namespace world::input;
	namespace
	{
		std::string encode(const Value& value)
		{
			rapidjson::StringBuffer buffer;
			rapidjson::Writer<rapidjson::StringBuffer> writer(buffer);
			value.Accept(writer);
			return buffer.GetString();
		}

		uint64_t positive(const Value& v, const char* key, const std::string& path)
		{
			uint64_t n = integer(v, key, path);
			require(0 < n, path + "." + key);
			return n;
		}

		uint64_t revision(const Value& v, const std::string& path)
		{
			require(1 == integer(v, "schema_version", path), path + ".schema_version");
			return positive(v, "revision", path);
		}

		_TyNames names(const Value& v, const char* key, const std::string& path)
		{
			_TyNames result;
			for (const auto& item : array(v, key, path).GetArray())
			{
				require(item.IsString() && 0 != item.GetStringLength() && result.insert(json::text(item)).second, path + "." + key);
			}
			return result;
		}

		std::vector<Condition> conditions(const Value& v, const char* key, const std::string& params, const std::string& path)
		{
			std::vector<Condition> out;
			for (const auto& item : array(v, key, path).GetArray())
			{
				Result<Condition> result = world::compile("{\"parameters\":" + params + ",\"condition\":" + encode(item) + "}");
				require(result.ok(), path + "." + key + "[" + std::to_string(out.size()) + "]");
				out.push_back(std::move(result).value());
			}
			return out;
		}

		_TyNames literals(const std::vector<Condition>& items, const std::string& path)
		{
			_TyNames out;
			for (const auto& item : items)
			{
				bool negative = "not" == item.m_op;
				const Condition& node = negative ? item.m_children.front() : item;
				require(!node.m_args.empty() && node.m_unit.empty(), path);
				std::string name = node.m_op + ":";
				for (const auto& arg : node.m_args)
				{
					require("var" == arg.m_kind, path);
					name += arg.m_id;
				}
				require(!container::with(out, name) && !container::with(out, "!" + name), path);
				out.insert(negative ? "!" + name : name);
			}
			return out;
		}

		struct Contract
		{
			std::map<std::string, std::string> m_params;
			_TyNames m_pre, m_hold, m_effects, m_evidence;
		};

		const std::map<std::string, Contract> contracts{
			{ "LocateObject", { { { "o", "Object" }, { "r", "Body" } }, {}, { "Ready:r" }, { "Located:o" }, { "object_tracking", "calibrated_pose" } } },
			{ "PickUp", { { { "o", "Object" }, { "r", "Body" }, { "s", "Surface" } }, { "Located:o", "SupportedBy:os", "CarryFree:r" }, { "Ready:r", "IdentityConsistent:o" }, { "Holding:ro", "!SupportedBy:os", "!CarryFree:r" }, { "tool_feedback", "object_tracking", "support_observation", "occupancy" } } },
			{ "PlaceObject", { { { "o", "Object" }, { "r", "Body" }, { "z", "Zone" } }, { "Holding:ro", "PlacementAllowed:z" }, { "Ready:r", "PlacementAllowed:z" }, { "At:oz", "SupportedBy:oz", "Stable:oz", "!Holding:ro", "CarryFree:r" }, { "tool_feedback", "object_tracking", "support_observation", "occupancy", "stability" } } }
		};

		SkillSpec skill(const Value& v, const std::string& path)
		{
			fields(v, path, { "id", "version", "parameters", "pre", "hold", "expected_effects", "post", "evidence", "timeout_ms" });
			SkillSpec s;
			s.m_id = text(v, "id", path);
			require(container::with(contracts, s.m_id), path + ".id");
			const Contract& c = contracts.at(s.m_id);
			s.m_version = positive(v, "version", path);
			s.m_timeout = positive(v, "timeout_ms", path);
			const Value& params = field(v, "parameters", path);
			require(params.IsObject(), path + ".parameters");
			for (const auto& p : params.GetObject())
			{
				require(p.value.IsString(), path + ".parameters");
				s.m_parameters.emplace(json::text(p.name), json::text(p.value));
			}
			require(c.m_params == s.m_parameters, path + ".parameters");
			std::string encoded = encode(params);
			s.m_pre = conditions(v, "pre", encoded, path);
			s.m_hold = conditions(v, "hold", encoded, path);
			s.m_effects = conditions(v, "expected_effects", encoded, path);
			s.m_post = conditions(v, "post", encoded, path);
			s.m_evidence = names(v, "evidence", path);
			require(c.m_pre == literals(s.m_pre, path + ".pre"), path + ".pre");
			require(c.m_hold == literals(s.m_hold, path + ".hold"), path + ".hold");
			require(c.m_effects == literals(s.m_effects, path + ".expected_effects"), path + ".expected_effects");
			require(c.m_effects == literals(s.m_post, path + ".post"), path + ".post");
			require(c.m_evidence == s.m_evidence, path + ".evidence");
			return s;
		}

		struct Method
		{
			std::string m_skill, m_release;
			_TyNames m_roles, m_constraints, m_retain, m_applicable;
			std::vector<std::string> m_stages;
		};

		const std::map<std::string, Method> methods{
			{ "VisualLocate", { "LocateObject", "", { "capture", "observe" }, { "frame_compatible", "evidence_coverage" }, {}, {}, { "capture", "observe", "to_world", "submit_verify" } } },
			{ "JawPick", { "PickUp", "JawPlace", { "capture", "observe", "move", "open", "close" }, { "frame_compatible", "evidence_coverage", "same_chain", "limits", "geometry", "release_path" }, { "move", "close" }, { "Graspable:o" }, { "pre_grasp", "open", "approach", "close", "contact", "lift", "verify" } } },
			{ "VacuumPick", { "PickUp", "VacuumPlace", { "capture", "observe", "move", "on" }, { "frame_compatible", "evidence_coverage", "same_chain", "limits", "geometry", "release_path" }, { "move", "on" }, { "Suctionable:o" }, { "pre_grasp", "approach", "on", "pressure", "lift", "verify" } } },
			{ "JawPlace", { "PlaceObject", "", { "capture", "observe", "move", "open" }, { "frame_compatible", "evidence_coverage", "same_chain", "limits", "geometry", "continuity" }, {}, {}, { "transfer", "lower", "open", "retreat", "verify" } } },
			{ "VacuumPlace", { "PlaceObject", "", { "capture", "observe", "move", "off" }, { "frame_compatible", "evidence_coverage", "same_chain", "limits", "geometry", "continuity" }, {}, {}, { "transfer", "lower", "off", "retreat", "verify" } } }
		};

		const std::map<std::string, std::string> operations{ { "capture", "camera.capture" }, { "observe", "scene.observe" }, { "move", "arm.move" }, { "open", "jaw.open" }, { "close", "jaw.close" }, { "on", "vacuum.on" }, { "off", "vacuum.off" } };

		void stages(StrategySpec& s, const Value& v, const Method& method, uint64_t budget, const std::string& path)
		{
			_TyNames ids;
			const Value& seq = array(v, "stages", path);
			require(method.m_stages.size() == seq.Size(), path + ".stages");
			for (const auto& item : seq.GetArray())
			{
				size_t index = s.m_stages.size();
				std::string at = path + ".stages[" + std::to_string(index) + "]";
				fields(item, at, { "id", "template", "role", "timeout_ms", "failure", "frame_from" });
				Stage stage;
				stage.m_id = text(item, "id", at);
				stage.m_template = text(item, "template", at);
				stage.m_timeout = positive(item, "timeout_ms", at);
				stage.m_failure = text(item, "failure", at);
				const std::string& name = stage.m_template;
				require(ids.insert(stage.m_id).second && method.m_stages[index] == name, at + ".template");
				require(stage.m_timeout <= budget, at + ".timeout_ms");
				budget -= stage.m_timeout;
				require((name.ends_with("verify") ? "observe_only" : "stop") == stage.m_failure, at + ".failure");
				static const _TyNames motion{ "pre_grasp", "approach", "lift", "transfer", "lower", "retreat" };
				std::string role = container::with(motion, name) ? "move" : container::with(operations, name) ? name
				                                                                                              : "";
				if (item.HasMember("role"))
				{
					stage.m_role = text(item, "role", at);
				}
				require(role == stage.m_role, at + ".role");
				if ("observe" == name)
				{
					stage.m_frame_from = text(item, "frame_from", at);
					require(s.m_stages.front().m_id + ".frame" == stage.m_frame_from, at + ".frame_from");
				}
				else
				{
					require(!item.HasMember("frame_from"), at + ".frame_from");
				}
				s.m_stages.push_back(std::move(stage));
			}
		}

		StrategySpec strategySpec(const Method& method, const Value& v, const CatalogSnapshot& catalog, const std::string& params, const std::string& path)
		{
			fields(v, path, { "id", "version", "skill_id", "skill_version", "cost", "roles", "constraints", "applicable", "retain", "stages", "release_strategy", "method_template" });
			StrategySpec s;
			s.m_id = text(v, "id", path);

			s.m_version = positive(v, "version", path);
			s.m_skill = text(v, "skill_id", path);
			s.m_skill_version = positive(v, "skill_version", path);
			require(method.m_skill == s.m_skill && 1 == s.m_version, path + ".skill_id");
			const SkillSpec& skillSpec = catalog.m_skills.at(s.m_skill);
			require(skillSpec.m_version == s.m_skill_version, path + ".skill_version");
			uint64_t cost = integer(v, "cost", path);
			require(UINT32_MAX >= cost, path + ".cost");
			s.m_cost = static_cast<uint32_t>(cost);
			s.m_constraints = names(v, "constraints", path);
			s.m_retain = names(v, "retain", path);
			s.m_applicable = conditions(v, "applicable", params, path);
			require(method.m_constraints == s.m_constraints, path + ".constraints");
			require(method.m_retain == s.m_retain, path + ".retain");
			require(method.m_applicable == literals(s.m_applicable, path + ".applicable"), path + ".applicable");
			const Value& roles = field(v, "roles", path);
			require(roles.IsObject() && method.m_roles.size() == roles.MemberCount(), path + ".roles");
			for (const auto& role : method.m_roles)
			{
				const Value& item = field(roles, role.c_str(), path + ".roles");
				std::string at = path + ".roles." + role;
				fields(item, at, { "name", "major", "minor" });
				uint64_t major = positive(item, "major", at), minor = integer(item, "minor", at);
				std::string name = text(item, "name", at);
				require(operations.at(role) == name && INT_MAX >= major && INT_MAX >= minor, at);
				s.m_roles.emplace(role, DefinitionKey{ name, static_cast<int>(major), static_cast<int>(minor) });
			}
			if (!method.m_release.empty())
			{
				const Value& release = field(v, "release_strategy", path);
				fields(release, path + ".release_strategy", { "id", "version" });
				s.m_release = text(release, "id", path);
				require(1 == integer(release, "version", path), path + ".release_strategy");
			}
			else
			{
				require(!v.HasMember("release_strategy"), path + ".release_strategy");
			}
			stages(s, v, method, skillSpec.m_timeout, path);
			return s;
		}
	}

	Result<CatalogSnapshot> compileCatalog(const std::string& skills, const std::string& strategies)
	{
		std::string file = "skills.json";
		try
		{
			CatalogSnapshot out;
			rapidjson::Document doc = parse(skills);
			fields(doc, "$", { "schema_version", "revision", "skills" });
			out.m_skills_revision = revision(doc, "$");
			std::map<std::string, std::string> params;
			for (const auto& v : array(doc, "skills", "$").GetArray())
			{
				std::string path = "$.skills[" + std::to_string(out.m_skills.size()) + "]";
				SkillSpec s = skill(v, path);
				require(params.emplace(s.m_id, encode(v["parameters"])).second, path + ".id");
				out.m_skills.emplace(s.m_id, std::move(s));
			}
			require(contracts.size() == out.m_skills.size(), "$.skills");
			for (const auto& [id, s] : out.m_skills)
			{
				for (const auto& item : s.m_effects)
				{
					bool negative = "not" == item.m_op;
					const Condition& node = negative ? item.m_children.front() : item;
					EffectKey key{ node.m_op, negative, {} };
					SkillMatch match{ id, {} };
					for (const auto& arg : node.m_args)
					{
						key.m_signature.push_back(s.m_parameters.at(arg.m_id));
						match.m_variables.push_back(arg.m_id);
					}
					out.m_index[key].push_back(std::move(match));
				}
			}
			file = "strategies.json";
			doc = parse(strategies);
			fields(doc, "$", { "schema_version", "revision", "strategies" });
			out.m_strategies_revision = revision(doc, "$");
			std::map<std::string, std::string> templates;
			_TyNames used;
			for (const auto& v : array(doc, "strategies", "$").GetArray())
			{
				std::string path = "$.strategies[" + std::to_string(out.m_strategies.size()) + "]";
				std::string id = text(v, "skill_id", path);
				require(container::with(params, id), path + ".skill_id");
				std::string name = text(v, "id", path);
				std::string layout = v.HasMember("method_template") ? text(v, "method_template", path) : name;
				require(container::with(methods, layout) && (layout == name || !container::with(methods, name)), path + ".method_template");
				StrategySpec s = strategySpec(methods.at(layout), v, out, params.at(id), path);
				templates.emplace(name, layout);
				used.insert(layout);
				require(out.m_strategies.emplace(s.m_id, std::move(s)).second, path + ".id");
			}
			require(methods.size() == used.size(), "$.strategies");
			for (const auto& [id, s] : out.m_strategies)
			{
				if (!s.m_release.empty())
				{
					require(container::with(templates, s.m_release) && methods.at(templates.at(id)).m_release == templates.at(s.m_release), "$.strategies." + id + ".release_strategy");
				}
				out.m_methods[s.m_skill].push_back(id);
			}
			return out;
		}
		catch (const Error& e)
		{
			return Error(e.m_code, e.m_message, file + e.m_path);
		}
	}

	Result<BindingProfile> parseProfile(const std::string& json, const ResolutionFrame& frame)
	{
		try
		{
			rapidjson::Document v = parse(json);
			fields(v, "$", { "schema_version", "revision", "calibration", "frame", "camera", "format", "input_format", "source", "coverage", "min_m", "max_m", "base_m", "reach_m", "height_m", "speed_m_s", "open_m", "close_m", "targets", "bodies" });
			BindingProfile p;
			require(nullptr != frame.snapshot(), "$.scope");
			p.m_scope = frame.snapshot()->scope();
			p.m_revision = revision(v, "$");
			p.m_calibration = positive(v, "calibration", "$");
			p.m_frame = text(v, "frame", "$");
			p.m_camera = text(v, "camera", "$");
			p.m_format = text(v, "format", "$");
			p.m_input = text(v, "input_format", "$");
			p.m_source = text(v, "source", "$");
			p.m_coverage = names(v, "coverage", "$");
			p.m_base = coordinates<3>(v, "base_m", "$");
			p.m_min = coordinates<3>(v, "min_m", "$");
			p.m_max = coordinates<3>(v, "max_m", "$");
			for (size_t i = 0; i < 3; ++i)
			{
				require(p.m_min[i] < p.m_max[i], "$.max_m");
			}
			p.m_reach = number(v, "reach_m", "$");
			p.m_height = number(v, "height_m", "$");
			p.m_speed = number(v, "speed_m_s", "$");
			p.m_open = number(v, "open_m", "$");
			p.m_close = number(v, "close_m", "$");
			require(0 < p.m_reach && 0 < p.m_height && 0 < p.m_speed && 0 <= p.m_close && p.m_close < p.m_open, "$.geometry");
			const Value& targets = field(v, "targets", "$");
			require(targets.IsObject(), "$.targets");
			for (const auto& item : targets.GetObject())
			{
				std::string id = json::text(item.name);
				p.m_targets.emplace(id, coordinates<3>(targets, id.c_str(), "$.targets"));
			}
			const std::optional<Body>& body = frame.context().m_body;
			require(body.has_value() && body->hasDevice(DeviceId{ p.m_camera }), "$.camera");
			p.m_base_frame = body->getTopology().getRoot().m_id.m_value;
			_TyNames tcp, tools;
			for (const auto& item : array(field(v, "bodies", "$"), p.m_scope.m_body_id.m_value.c_str(), "$.bodies").GetArray())
			{
				std::string path = "$.bodies." + p.m_scope.m_body_id.m_value + "[" + std::to_string(p.m_chains.size()) + "]";
				fields(item, path, { "tool", "device", "arm", "tcp_id", "profile_id", "arm_net_kg", "rated_kg", "combined_kg", "offset_m" });
				Chain c;
				c.m_tool = text(item, "tool", path);
				c.m_device = text(item, "device", path);
				c.m_arm = text(item, "arm", path);
				if (item.HasMember("tcp_id"))
				{
					c.m_tcp = text(item, "tcp_id", path);
				}
				c.m_profile = text(item, "profile_id", path);
				c.m_net = number(item, "arm_net_kg", path);
				c.m_rated = number(item, "rated_kg", path);
				if (item.HasMember("combined_kg"))
				{
					c.m_combined = number(item, "combined_kg", path);
				}
				c.m_offset = coordinates<3>(item, "offset_m", path);
				require(0 < c.m_net && 0 < c.m_rated && (!item.HasMember("combined_kg") || 0 < c.m_combined) && (c.m_tcp.empty() || tcp.insert(c.m_tcp).second) && tools.insert(c.m_tool).second, path);
				require(body->hasDevice(DeviceId{ c.m_device }) && body->hasDevice(DeviceId{ c.m_arm }), path + ".device");
				require(p.m_chains.emplace(c.m_device, std::move(c)).second, path + ".device");
			}
			return p;
		}
		catch (const Error& e)
		{
			return e;
		}
	}

	Result<StepRequest> parseStep(const std::string& json)
	{
		try
		{
			rapidjson::Document v = parse(json);
			fields(v, "$", { "request_id", "task_id", "step_id", "skill_id", "version", "args", "deadline_ms", "destination" });
			StepRequest req;
			req.m_id = text(v, "request_id", "$");
			req.m_task = text(v, "task_id", "$");
			req.m_step = text(v, "step_id", "$");
			req.m_skill = text(v, "skill_id", "$");
			req.m_version = positive(v, "version", "$");
			req.m_deadline = positive(v, "deadline_ms", "$");
			const Value& args = field(v, "args", "$");
			require(args.IsObject(), "$.args");
			auto entity = [](const Value& item, const std::string& path)
			{
				fields(item, path, { "kind", "id" });
				return world::EntityRef{ text(item, "kind", path), text(item, "id", path) };
			};
			for (const auto& item : args.GetObject())
			{
				std::string name = json::text(item.name);
				req.m_args.emplace(name, entity(item.value, "$.args." + name));
			}
			if (v.HasMember("destination"))
			{
				req.m_destination = entity(v["destination"], "$.destination");
			}
			return req;
		}
		catch (const Error& e)
		{
			return e;
		}
	}
}

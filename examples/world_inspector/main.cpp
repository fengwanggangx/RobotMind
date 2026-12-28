#include "worldJson.h"
#include <fstream>
#include <iostream>
#include <rapidjson/stringbuffer.h>
#include <rapidjson/writer.h>
#include <robotmind/adapters/simulation.h>
#include <robotmind/capability/runtime.h>
#include <robotmind/world/model.h>

using namespace robotmind;
using namespace robotmind::world;
using namespace robotmind::world::input;

namespace
{
	using _TyWriter = rapidjson::Writer<rapidjson::StringBuffer>;

	template <class T>
	T checked(Result<T>&& result)
	{
		if (!result.ok())
		{
			throw result.error();
		}
		return std::move(result).value();
	}

	std::string readFile(const char* path)
	{
		std::ifstream input(path, std::ios::binary);
		if (!input)
		{
			throw Error("INPUT", "Cannot open file", path);
		}
		return std::string(std::istreambuf_iterator<char>(input), {});
	}

	void apply(SimWorld& sim, const WorldConfig& cfg, const Value& obj)
	{
		for (const auto& item : array(obj, "items", "$").GetArray())
		{
			fields(item, "$.items", { "channel", "id", "value", "unit", "frame" });
			Observation observation;
			observation.m_key.m_symbol = text(item, "channel", "$.items");
			if (item.HasMember("id"))
			{
				observation.m_key.m_id = text(item, "id", "$.items");
			}
			if (item.HasMember("unit"))
			{
				observation.m_unit = text(item, "unit", "$.items");
			}
			const Value& value = field(item, "value", "$.items");
			if (value.IsBool())
			{
				observation.m_value = value.GetBool();
			}
			else if (value.IsNumber())
			{
				observation.m_value = value.GetDouble();
			}
			else
			{
				Pose pose;
				pose.m_xyz = coordinates<3>(item, "value", "$.items");
				pose.m_frame = item.HasMember("frame") ? text(item, "frame", "$.items") : cfg.m_frame;
				pose.m_calibration = cfg.m_calibration;
				observation.m_value = pose;
			}
			sim.apply(observation);
		}
	}

	void explain(_TyWriter& writer, const Explanation& node)
	{
		writer.StartObject();
		writer.Key("op");
		writer.String(node.m_op.c_str());
		writer.Key("path");
		writer.String(node.m_path.c_str());
		writer.Key("args");
		writer.StartArray();
		for (const auto& arg : node.m_args)
		{
			writer.String(arg.m_id.c_str());
		}
		writer.EndArray();
		writer.Key("truth");
		writer.String(Truth::True == node.m_truth ? "TRUE" : Truth::False == node.m_truth ? "FALSE"
		                                                                                  : "UNKNOWN");
		writer.Key("reason");
		writer.String(node.m_reason.c_str());
		writer.Key("values");
		writer.StartArray();
		for (double value : node.m_values)
		{
			writer.Double(value);
		}
		writer.EndArray();
		writer.Key("evidence");
		writer.StartArray();
		for (const auto& ev : node.m_evidence)
		{
			writer.StartObject();
			writer.Key("source");
			writer.String(ev.m_source.c_str());
			writer.Key("channel");
			writer.String(ev.m_key.m_symbol.c_str());
			writer.Key("id");
			writer.String(ev.m_key.m_id.c_str());
			writer.Key("generation");
			writer.Uint64(ev.m_generation);
			writer.Key("seq");
			writer.Uint64(ev.m_seq);
			writer.Key("item");
			writer.Uint64(ev.m_index);
			writer.Key("sample_ms");
			writer.Uint64(ev.m_sample);
			writer.Key("until_ms");
			writer.Uint64(ev.m_until);
			writer.EndObject();
		}
		writer.EndArray();
		writer.Key("children");
		writer.StartArray();
		for (const auto& child : node.m_children)
		{
			explain(writer, child);
		}
		writer.EndArray();
		writer.EndObject();
	}

	void emit(WorldModel& model, const WorldSnapshot& view, const Evaluation& result, const std::string& op, const std::string& status, uint64_t sequence)
	{
		rapidjson::StringBuffer buffer;
		_TyWriter writer(buffer);
		writer.StartObject();
		writer.Key("event_type");
		writer.String(op.c_str());
		writer.Key("seq");
		writer.Uint64(sequence);
		writer.Key("trace_id");
		writer.String("simulation");
		writer.Key("events");
		writer.StartArray();
		if ("sample" == op || "deliver" == op)
		{
			static const _TyNames accepted{ "", "WAITING", "VERIFIED", "CONTRADICTED", "VERIFICATION_UNCERTAIN" };
			writer.String(container::with(accepted, status) ? "ObservationAccepted" : "ObservationRejected");
		}
		if ("release" == op || "move" == op || "grip" == op)
		{
			writer.String("ImpactInvalidated");
		}
		if ("fence" == op)
		{
			writer.String("VerificationOpened");
		}
		auto changes = model.drainChanges();
		if (!changes.empty())
		{
			writer.String("FactsChanged");
		}
		for (const auto& change : changes)
		{
			if (std::any_of(change.m_changes.begin(), change.m_changes.end(), [](const Change& item)
			{
				return item.m_recheck;
			}))
			{
				writer.String("RecheckRequested");
				break;
			}
		}
		writer.String("ConditionEvaluated");
		writer.EndArray();
		writer.Key("status");
		writer.String(status.c_str());
		writer.Key("session_id");
		writer.Uint64(view.m_scope.m_session);
		writer.Key("epoch");
		writer.Uint64(view.m_scope.m_epoch);
		writer.Key("body");
		writer.String(view.m_scope.m_body.c_str());
		writer.Key("world_config_revision");
		writer.Uint64(view.m_scope.m_revision);
		writer.Key("time_ms");
		writer.Uint64(view.m_now);
		writer.Key("revision");
		writer.Uint64(view.m_revision);
		writer.Key("changes");
		writer.StartArray();
		for (const auto& change : changes)
		{
			for (const auto& item : change.m_changes)
			{
				writer.StartObject();
				writer.Key("symbol");
				writer.String(item.m_key.m_symbol.c_str());
				writer.Key("id");
				writer.String(item.m_key.m_id.c_str());
				writer.Key("revision");
				writer.Uint64(item.m_after);
				writer.Key("reason");
				writer.String(item.m_reason.c_str());
				writer.Key("recheck");
				writer.Bool(item.m_recheck);
				writer.EndObject();
			}
		}
		writer.EndArray();
		writer.Key("condition");
		explain(writer, result.m_root);
		writer.EndObject();
		std::cout << buffer.GetString() << "\n";
	}

	void importMounts(const Body& body, WorldConfig& cfg)
	{
		const BodyTopology& tree = body.getTopology();
		auto nodes = tree.getAllNodes();
		bool changed = true;
		while (changed)
		{
			changed = false;
			for (const auto& node : nodes)
			{
				const std::string& id = node.m_id.m_value;
				if (tree.getRoot().m_id == node.m_id || cfg.m_frame == id || container::with(cfg.m_edges, id))
				{
					continue;
				}
				std::optional<MountRelation> relation = checked(tree.getMountRelation(node.m_id));
				if (!relation.has_value())
				{
					continue;
				}
				const MountRelation& mount = *relation;
				const std::string& parent = mount.m_parent.m_value;
				if (!mount.m_movable && mount.m_transform.has_value() && (cfg.m_frame == parent || container::with(cfg.m_edges, parent)))
				{
					cfg.m_edges.emplace(id, Edge{ { mount.m_transform->m_translation_m, mount.m_transform->m_rotation_xyzw, parent, cfg.m_calibration } });
					changed = true;
				}
			}
		}
	}

	Observation readiness(const Body& body)
	{
		Observation observation{ { "ready" }, body.isActive() };
		if (!body.isActive())
		{
			return observation;
		}
		bool unknown = Health::Unknown == body.getState().m_health;
		for (const auto& device : body.getRequiredDevices())
		{
			if (!device.isReady() || (Health::Unknown != device.getHealth() && !device.isHealthy()))
			{
				observation.m_value = false;
				return observation;
			}
			unknown = unknown || Health::Unknown == device.getHealth();
		}
		if (unknown)
		{
			observation.m_value = std::monostate{};
			observation.m_missing = "HEALTH_UNKNOWN";
		}
		return observation;
	}

	void run(char** argv)
	{
		BodyManager manager;
		BodyId id = checked(manager.loadBody(argv[1]));
		ProviderPlan plan = checked(loadProviderPlan(argv[2], id));
		CapabilityRuntime runtime(manager);
		checked(runtime.activateAndAssemble(simulationInput(), plan, 0));
		_TySnapshot registry = runtime.snapshot();
		require(RegistryMode::Ready == registry->mode(), "registry");
		const RegistryScope& active = registry->scope();
		WorldConfig cfg = checked(parseWorld(readFile(argv[3])));
		Body body = checked(manager.getActiveSnapshot());
		importMounts(body, cfg);
		WorldScope scope{ active.m_session, active.m_epoch, cfg.m_revision, active.m_body_id.m_value, active.m_config };
		WorldModel model;
		checked(model.activate(scope, cfg, 0));
		std::map<std::string, std::unique_ptr<ObservationPort>> ports;
		for (const auto& [name, source] : cfg.m_sources)
		{
			if (!source.m_provider.empty())
			{
				require(container::with(registry->providers(), source.m_provider) && registry->providers().at(source.m_provider) == source.m_generation, name);
			}
			ports[name] = checked(model.connect(name, source.m_generation));
		}
		if (container::with(ports, "body"))
		{
			checked(ports.at("body")->ingest({ scope, 1, 0, cfg.m_sources.at("body").m_max_ttl, { readiness(body) } }, 0));
		}
		SimWorld sim;
		rapidjson::Document initial = parse(readFile(argv[4]));
		fields(initial, "$", { "object", "items" });
		require(cfg.m_object == text(initial, "object", "$"), "$.object");
		apply(sim, cfg, initial);
		rapidjson::Document script = parse(readFile(argv[5]));
		fields(script, "$", { "goal", "events", "bindings" });
		rapidjson::StringBuffer buffer;
		_TyWriter writer(buffer);
		field(script, "goal", "$").Accept(writer);
		Condition goal = checked(compile(buffer.GetString()));
		_TyBindings args;
		for (const auto& [name, kind] : goal.m_parameters)
		{
			if (script.HasMember("bindings"))
			{
				args[name] = { kind, text(script["bindings"], name.c_str(), "$.bindings") };
			}
			else if ("Body" == kind)
			{
				args[name] = { kind, scope.m_body };
			}
			else if ("Object" == kind)
			{
				args[name] = { kind, cfg.m_object };
			}
			else if ("Zone" == kind && 1 == cfg.m_zones.size())
			{
				args[name] = { kind, cfg.m_zones.begin()->first };
			}
			else
			{
				throw Error("AMBIGUOUS_TARGET", "Explicit binding required", name);
			}
		}
		std::optional<ObservationBatch> pending;
		std::string source;
		ImpactToken token;
		std::optional<VerificationWindow> window;
		uint64_t sequence = 0;
		uint64_t now = 0;
		WorldSnapshot initialView = checked(model.snapshot(now));
		emit(model, initialView, checked(evaluate(goal, args, initialView)), "WorldActivated", "", sequence);
		for (const auto& ev : array(script, "events", "$").GetArray())
		{
			++sequence;
			fields(ev, "$.events", { "at", "op", "source", "seq", "frame", "ttl", "tool", "items", "deadline", "expect_error" });
			now = integer(ev, "at", "$.events");
			std::string op = text(ev, "op", "$.events");
			checked(model.tick(now));
			std::string status;
			if ("change" == op)
			{
				apply(sim, cfg, ev);
			}
			else if ("release" == op || "move" == op || "grip" == op)
			{
				ImpactKind kind = "release" == op ? ImpactKind::Release : "move" == op ? ImpactKind::Move
				                                                                       : ImpactKind::Grip;
				token = checked(model.invalidate({ kind, "simulation", std::to_string(sequence), text(ev, "tool", "$"), scope }, now));
				window.reset();
			}
			else if ("fence" == op)
			{
				window = checked(model.beginVerification(token, now, integer(ev, "deadline", "$"), now));
			}
			else if ("revoke" == op)
			{
				std::string name = text(ev, "source", "$");
				require(container::with(ports, name), "source");
				checked(model.revoke(name, cfg.m_sources.at(name).m_generation, now));
			}
			else if ("sample" == op || "capture" == op || "deliver" == op)
			{
				if ("deliver" != op)
				{
					require(!pending.has_value(), "pending");
					source = text(ev, "source", "$");
					require("body" != source && container::with(ports, source), "source");
					const Source& sensor = cfg.m_sources.at(source);
					std::optional<Round> round;
					if (ev.HasMember("frame"))
					{
						round = Round{ "scene", cfg.m_object, integer(ev, "frame", "$") };
					}
					pending = sim.sample(scope, sensor.m_channels, integer(ev, "seq", "$"), now, ev.HasMember("ttl") ? integer(ev, "ttl", "$") : sensor.m_max_ttl, round);
				}
				if ("capture" != op)
				{
					require(pending.has_value(), "pending");
					Result<uint64_t> result = ports.at(source)->ingest(*pending, now);
					if (ev.HasMember("expect_error"))
					{
						status = text(ev, "expect_error", "$");
						require(!result.ok() && status == result.error().m_code, "expect_error");
					}
					else
					{
						checked(std::move(result));
						if (pending->m_round.has_value())
						{
							checked(model.sealFrame(scope, *pending->m_round, now));
						}
					}
					pending.reset();
				}
			}
			else
			{
				require("query" == op, "op");
			}
			WorldSnapshot view = checked(model.snapshot(now));
			if (window.has_value() && status.empty())
			{
				status = checked(model.verify(*window, goal, args, now)).m_status;
			}
			emit(model, view, checked(evaluate(goal, args, view)), op, status, sequence);
		}
		WorldSnapshot finalView = checked(model.snapshot(now));
		checked(model.close(scope, now));
		emit(model, finalView, checked(evaluate(goal, args, finalView)), "WorldClosed", "", ++sequence);
	}
}

int main(int argc, char** argv)
{
	if (6 != argc)
	{
		std::cerr << "WorldInspector body.json providers.json world.json initial.json events.json\n";
		return 2;
	}
	try
	{
		run(argv);
		return 0;
	}
	catch (const Error& err)
	{
		std::cerr << err.m_code << " " << err.m_message << " " << err.m_path << "\n";
		return 1;
	}
}

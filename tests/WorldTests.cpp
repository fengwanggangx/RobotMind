#include <fstream>
#include <iostream>
#include <robotmind/adapters/simulation.h>
#include <robotmind/common/numeric.h>
#include <robotmind/world/model.h>
#include <source_location>
#include <stdexcept>

using namespace robotmind;
using namespace robotmind::world;

namespace
{
	void check(bool pass, std::source_location at = std::source_location::current())
	{
		if (!pass)
		{
			throw std::runtime_error("Assertion at " + std::to_string(at.line()));
		}
		std::cout << "PASS W line " << at.line() << "\n";
	}

	template <class T>
	T take(Result<T>&& result, std::source_location at = std::source_location::current())
	{
		if (!result.ok())
		{
			throw std::runtime_error(result.error().m_code + " " + result.error().m_path + " at " + std::to_string(at.line()));
		}
		return std::move(result).value();
	}

	template <class T>
	void fails(const Result<T>& result, const std::string& code, std::source_location at = std::source_location::current())
	{
		check(!result.ok() && code == result.error().m_code, at);
	}

	Pose point(double x, const std::string& frame = "table")
	{
		return { { x, 0, 0.1 }, { 0, 0, 0, 1 }, frame, 1 };
	}

	Observation mass(double value)
	{
		return { { "mass" }, value, "kg" };
	}

	std::string expression(const std::string& node)
	{
		return R"({"parameters":{},"condition":)" + node + "}";
	}

	const std::string ready = R"({"pred":"Ready","args":[{"entity":{"kind":"Body","id":"robot_c"}}]})";
	const std::string weight = R"({"attr":"Mass","args":[{"entity":{"kind":"Object","id":"bottle"}}]})";
	const std::string compareMass = R"({"cmp":"le","left":)" + weight + R"(,"right":{"value":0.8,"unit":"kg"}})";
	const std::string delivery = R"({"parameters":{"o":"Object","r":"Body","z":"Zone"},"condition":{"all":[
{"pred":"At","args":[{"var":"o"},{"var":"z"}]},
{"pred":"SupportedBy","args":[{"var":"o"},{"var":"z"}]},
{"pred":"Stable","args":[{"var":"o"},{"var":"z"}]},
{"not":{"pred":"Holding","args":[{"var":"r"},{"var":"o"}]}},
{"pred":"CarryFree","args":[{"var":"r"}]}]}})";
	const _TyBindings args{ { "r", { "Body", "robot_c" } }, { "o", { "Object", "bottle" } }, { "z", { "Zone", "delivery" } } };

	struct Fixture
	{
		WorldConfig m_cfg;
		WorldScope m_scope{ 1, 1, 1, "robot_c", "fixture" };
		WorldModel m_model;
		std::unique_ptr<ObservationPort> m_sensor, m_scale;
		uint64_t m_seq{};
		Condition m_goal = take(compile(delivery));

		explicit Fixture(const WorldConfig& cfg) : m_cfg(cfg)
		{
			m_cfg.m_sources.at("sensor").m_channels.insert({ "ready", "transform", "visible" });
			m_cfg.m_sources["audit"] = { { "mass" }, 1, 600, 0, false };
			restart();
		}

		void restart()
		{
			take(m_model.activate(m_scope, m_cfg, 0));
			m_sensor = take(m_model.connect("sensor", 1));
			m_scale = take(m_model.connect("scale", 1));
			m_seq = 0;
		}

		WorldSnapshot view(uint64_t now)
		{
			return take(m_model.snapshot(now));
		}

		Truth truth(const std::string& name, uint64_t now, const std::string& id = {})
		{
			WorldSnapshot snapshot = view(now);
			return snapshot.find({ name, id }).truth();
		}

		ObservationBatch batch(uint64_t seq, uint64_t now, double kg = 0.55)
		{
			return { m_scope, seq, now, 600, { mass(kg) } };
		}

		uint64_t send(uint64_t now, const std::vector<Observation>& items)
		{
			return take(m_sensor->ingest({ m_scope, ++m_seq, now, 600, items }, now));
		}

		void frame(uint64_t now, double x, bool held = false, bool support = true, bool occupied = false, const std::string& tool = "jaw", bool reverse = false)
		{
			Round round{ "scene", "bottle", ++m_seq };
			ObservationBatch input{ m_scope, m_seq, now, 600, { { { "identity" }, true }, { { "pose" }, point(x) }, { { "support", "delivery_pad" }, support }, { { "occupied" }, occupied }, { { "engaged", "jaw" }, held && "jaw" == tool }, { { "engaged", "cup" }, held && "cup" == tool }, { { "toolPose", tool }, point(0.5) } }, round };
			if (reverse)
			{
				std::reverse(input.m_items.begin(), input.m_items.end());
			}
			take(m_sensor->ingest(input, now));
			take(m_model.sealFrame(m_scope, round, now));
		}

		Evaluation goal(uint64_t now)
		{
			return take(evaluate(m_goal, args, view(now)));
		}

		Evaluation evaluateMass(uint64_t now)
		{
			return take(evaluate(take(compile(expression(compareMass))), {}, view(now)));
		}

		ImpactToken release(uint64_t now)
		{
			return take(m_model.invalidate({ ImpactKind::Release, "try", "open", "jaw", m_scope }, now));
		}
	};

	void inputCases(int number, Fixture& f, const std::string& json)
	{
		WorldModel& model = f.m_model;
		ObservationPort& sensor = *f.m_sensor;
		ObservationBatch batch = f.batch(8, 10);
		switch (number)
		{
		case 1:
		case 2: {
			SimWorld sim;
			sim.apply({ { "pose" }, point(0.5) });
			sim.apply({ { "identity" }, true });
			check(Truth::Unknown == f.goal(0).m_root.m_truth);
			check(Truth::Unknown == f.truth("At", 0, "delivery"));
			ObservationBatch captured = sim.sample(f.m_scope, { "pose", "identity" }, 1, 1, 600);
			sim.apply({ { "pose" }, point(0.1) });
			take(sensor.ingest(captured, 20));
			check(Truth::True == f.truth("At", 20, "delivery"));
			take(sensor.ingest(sim.sample(f.m_scope, { "pose", "identity" }, 2, 21, 600), 21));
			check(Truth::False == f.truth("At", 21, "delivery"));
			break;
		}
		case 3: {
			take(sensor.ingest(batch, 10));
			WorldSnapshot old = f.view(10);
			take(model.revoke("sensor", 1, 11));
			fails(sensor.ingest(batch, 11), "STALE_SOURCE");
			std::unique_ptr<ObservationPort> next = take(model.connect("sensor", 2));
			take(next->ingest(f.batch(1, 12), 12));
			++f.m_scope.m_epoch;
			take(model.activate(f.m_scope, f.m_cfg, 13));
			fails(next->ingest(batch, 13), "SCOPE_MISMATCH");
			++f.m_scope.m_session;
			f.restart();
			fails(f.m_sensor->ingest(batch, 0), "SCOPE_MISMATCH");
			check(0.55 == std::get<double>(old.find({ "Mass" }).m_value));
			check(Truth::Unknown == f.evaluateMass(0).m_root.m_truth);
			break;
		}
		case 4: {
			WorldConfig bad = f.m_cfg;
			bad.m_zones.at("delivery").m_surface = "absent";
			check(!model.activate({ 1, 2, 1, "robot_c", "fixture" }, bad, 1).ok());
			bad = f.m_cfg;
			bad.m_edges["a"] = { point(0, "b") };
			bad.m_edges["b"] = { point(0, "a") };
			check(!validate(bad).ok());
			bad = f.m_cfg;
			bad.m_max_gap = 199;
			check(!validate(bad).ok());
			for (const std::string& prefix : { std::string("{\"unknown\":0,"), std::string("{\"object\":\"another\",") })
			{
				Result<WorldConfig> invalid = parseWorld(prefix + json.substr(1));
				check(!invalid.ok() && !invalid.error().m_path.empty());
			}
			check(f.m_scope == f.view(1).m_scope);
			break;
		}
		case 5: {
			fails(model.connect("intruder", 1), "STALE_SOURCE");
			fails(f.m_scale->ingest({ f.m_scope, 1, 0, 600, { { { "ready" }, true } } }, 0), "UNAUTHORIZED_CHANNEL");
			fails(sensor.ingest(f.batch(1, 0, INFINITY), 0), "INVALID_OBSERVATION");
			fails(sensor.ingest(batch, 0), "FUTURE_SAMPLE");
			batch.m_ttl = 0;
			fails(sensor.ingest(batch, 10), "INVALID_TTL");
			batch = f.batch(1, UINT64_MAX - 10);
			fails(sensor.ingest(batch, batch.m_sample), "INVALID_TTL");
			check(Truth::Unknown == f.evaluateMass(UINT64_MAX - 10).m_root.m_truth);
			break;
		}
		case 6: {
			uint64_t before = f.view(0).m_revision;
			batch.m_items.push_back({ { "identity" }, true });
			batch.m_items.push_back({ { "width" }, 0.1, "kg" });
			fails(sensor.ingest(batch, 10), "INVALID_OBSERVATION");
			check(before == f.view(10).m_revision);
			batch.m_items.back().m_unit = "m";
			check(before + 1 == take(sensor.ingest(batch, 10)));
			check(Truth::True == f.truth("IdentityConsistent", 10));
			break;
		}
		case 7: {
			uint64_t version = take(sensor.ingest(batch, 10));
			fails(sensor.ingest(f.batch(7, 11), 11), "OUT_OF_ORDER");
			check(version == take(sensor.ingest(batch, 12)));
			fails(sensor.ingest(f.batch(8, 10, 0.7), 12), "SEQUENCE_CONFLICT");
			fails(sensor.ingest(f.batch(9, 9), 12), "OUT_OF_ORDER");
			check(version == f.view(12).m_revision);
			check(Truth::Unknown == f.evaluateMass(610).m_root.m_truth);
			break;
		}
		case 8: {
			take(sensor.ingest(batch, 10));
			ObservationBatch conflict = f.batch(1, 20, 1.3);
			conflict.m_ttl = 300;
			take(f.m_scale->ingest(conflict, 20));
			check(Truth::Unknown == f.evaluateMass(20).m_root.m_truth);
			bool recheck = false;
			for (const auto& changes : model.drainChanges())
			{
				for (const auto& change : changes.m_changes)
				{
					recheck = recheck || change.m_recheck;
				}
			}
			check(recheck);
			check(Truth::True == f.evaluateMass(320).m_root.m_truth);
			break;
		}
		case 9: {
			++f.m_scope.m_epoch;
			f.m_cfg.m_tolerances["mass"] = 0.1;
			f.restart();
			take(f.m_sensor->ingest(f.batch(1, 0, 0.79), 0));
			take(take(model.connect("audit", 1))->ingest(f.batch(1, 0, 2), 0));
			check(Truth::True == f.evaluateMass(0).m_root.m_truth);
			take(f.m_scale->ingest(f.batch(1, 1, 0.81), 1));
			check("CONFLICT" == f.evaluateMass(1).m_root.m_reason);
			break;
		}
		case 10:
		case 11: {
			uint64_t version = take(sensor.ingest(batch, 10));
			check(Truth::True == f.evaluateMass(609).m_root.m_truth);
			if (11 == number)
			{
				check(version < take(sensor.ingest(f.batch(9, 609), 609)));
			}
			check((10 == number ? Truth::Unknown : Truth::True) == f.evaluateMass(610).m_root.m_truth);
			uint64_t current = f.view(610).m_revision;
			check(current == f.view(611).m_revision);
			fails(model.tick(1), "TIME_REGRESSION");
			break;
		}
		}
	}

	void rulesCases(int number, Fixture& f)
	{
		switch (number)
		{
		case 12: {
			WorldConfig dynamic = f.m_cfg;
			dynamic.m_edges["camera"] = { point(0), true };
			Fixture calibrated(dynamic);
			calibrated.send(0, { { { "transform", "camera" }, point(0.4) }, { { "identity" }, true }, { { "pose" }, point(0.1, "camera") } });
			check(Truth::True == calibrated.truth("At", 0, "delivery"));
			calibrated.send(1, { { { "pose" }, point(0.1, "camera") } });
			check(Truth::Unknown == calibrated.truth("Located", 1));
			Pose bad = point(0);
			bad.m_rotation = {};
			fails(f.m_sensor->ingest({ f.m_scope, 1, 0, 600, { { { "pose" }, bad } } }, 0), "INVALID_OBSERVATION");
			f.send(1, { { { "pose" }, point(0.4) }, { { "identity" }, true }, { { "toolPose", "jaw" }, point(0, "missing") } });
			WorldSnapshot view = f.view(1);
			check("TRANSFORM_MISSING" == view.find({ "toolPose", "jaw" }).m_reason);
			check(Truth::True == f.truth("Located", 1));
			ObservationBatch unaligned{ f.m_scope, 2, 1, 600, { { { "pose" }, point(0.4) } } };
			unaligned.m_aligned = false;
			take(f.m_sensor->ingest(unaligned, 2));
			check(Truth::Unknown == f.truth("Located", 2));
			++f.m_scope.m_session;
			++f.m_scope.m_revision;
			++f.m_cfg.m_revision;
			++f.m_cfg.m_calibration;
			f.restart();
			f.send(0, { { { "pose" }, point(0.4) }, { { "identity" }, true } });
			check(Truth::Unknown == f.truth("Located", 0));
			break;
		}
		case 13: {
			f.m_scope.m_body = "robot_d";
			f.m_cfg.m_tools.clear();
			f.m_cfg.m_edges["camera"] = { point(0.4) };
			f.restart();
			f.send(1, { { { "identity" }, true }, { { "pose" }, point(0.1, "camera") } });
			check(Truth::True == f.truth("Located", 1));
			check(Truth::True == f.truth("At", 1, "delivery"));
			check(Truth::Unknown == f.truth("CarryFree", 1));
			break;
		}
		case 14: {
			++f.m_scope.m_epoch;
			Zone zone = f.m_cfg.m_zones.at("delivery");
			zone.m_min[0] = 0.7;
			f.m_cfg.m_zones["other"] = zone;
			f.restart();
			f.frame(0, 0.4);
			check(Truth::True == f.truth("At", 0, "delivery"));
			check(Truth::False == f.truth("At", 0, "other"));
			f.frame(200, 0.800001);
			check(Truth::False == f.truth("At", 200, "delivery"));
			break;
		}
		case 15: {
			check(Truth::Unknown == f.truth("CarryFree", 0));
			f.frame(1, 0.5, true, false, true);
			check(Truth::Unknown == f.truth("Holding", 1));
			check(Truth::False == f.truth("CarryFree", 1));
			f.frame(201, 0.5, true, false, false);
			WorldSnapshot view = f.view(201);
			check("INCONSISTENT" == view.find({ "Holding" }).m_reason);
			check(Truth::Unknown == f.truth("CarryFree", 201));
			break;
		}
		case 16: {
			f.frame(0, 0.5, true, false, true);
			f.frame(200, 0.501, true, false, true);
			check(Truth::True == f.truth("Holding", 200));
			f.frame(400, 0.51, true, false, true);
			check(Truth::False == f.truth("Holding", 400));
			f.frame(600, 0.51, true, false, true, "cup");
			check(Truth::Unknown == f.truth("Holding", 600));
			++f.m_seq;
			f.frame(800, 0.51, true, false, true, "cup");
			check(Truth::Unknown == f.truth("Holding", 800));
			take(f.m_model.revoke("sensor", 1, 801));
			check(Truth::Unknown == f.truth("Holding", 801));
			break;
		}
		case 17: {
			WorldConfig split = f.m_cfg;
			split.m_sources["contact"] = { { "support", "engaged" } };
			Fixture grouped(split);
			std::unique_ptr<ObservationPort> contact = take(grouped.m_model.connect("contact", 1));
			for (uint64_t seq : { 1, 2 })
			{
				uint64_t now = seq * 200;
				Round round{ "scene", "bottle", seq };
				take(grouped.m_sensor->ingest({ grouped.m_scope, seq, now, 600, { { { "pose" }, point(0.5) }, { { "identity" }, true } }, round }, now));
				take(contact->ingest({ grouped.m_scope, seq, now, 600, { { { "engaged", "jaw" }, false }, { { "engaged", "cup" }, false }, { { "support", "delivery_pad" }, true } }, round }, now));
				check(Truth::Unknown == grouped.truth("Stable", now, "delivery"));
				take(grouped.m_model.sealFrame(grouped.m_scope, round, now));
				fails(contact->ingest({ grouped.m_scope, seq + 1, now, 600, { { { "engaged", "jaw" }, true } }, round }, now), "STALE_FRAME");
			}
			check(Truth::True == grouped.truth("Stable", 400, "delivery"));
			for (uint64_t interval : { 199, 200, 401 })
			{
				Fixture pair(f.m_cfg);
				pair.frame(0, 0.5);
				check(Truth::Unknown == pair.truth("Stable", 0, "delivery"));
				pair.frame(interval, 0.5);
				check((200 == interval ? Truth::True : Truth::Unknown) == pair.truth("Stable", interval, "delivery"));
			}
			break;
		}
		case 18: {
			WorldConfig uncertain = f.m_cfg;
			uncertain.m_tolerances["pose"] = 0.001;
			uncertain.m_sources["second"] = { { "pose" } };
			Fixture mixed(uncertain);
			mixed.frame(0, 0.5);
			std::unique_ptr<ObservationPort> second = take(mixed.m_model.connect("second", 1));
			take(second->ingest({ mixed.m_scope, 1, 200, 600, { { { "pose" }, point(0.505001) } }, Round{ "scene", "bottle", 2 } }, 200));
			mixed.frame(200, 0.505);
			WorldSnapshot conflict = mixed.view(200);
			check("CONFLICT" == conflict.find({ "Stable", "delivery" }).m_reason);
			f.frame(0, 0.5);
			f.frame(200, 0.505);
			check(Truth::True == f.truth("Stable", 200, "delivery"));
			f.frame(400, 0.510001);
			check(Truth::False == f.truth("Stable", 400, "delivery"));
			check(Truth::Unknown == f.truth("Stable", 800, "delivery"));
			break;
		}
		case 19: {
			f.frame(0, 0.5, true, false, true);
			check(Truth::False == f.goal(0).m_root.m_truth);
			f.send(1, { { { "support", "delivery_pad" }, {}, "", "TRACK_LOST" }, { { "engaged", "jaw" }, false }, { { "occupied" }, false } });
			check(Truth::Unknown == f.goal(1).m_root.m_truth);
			f.frame(200, 0.5);
			f.frame(400, 0.5);
			check(Truth::True == f.goal(400).m_root.m_truth);
			break;
		}
		case 20: {
			std::string identity = R"({"pred":"IdentityConsistent","args":[{"entity":{"kind":"Object","id":"bottle"}}]})";
			for (Truth a : { Truth::Unknown, Truth::True, Truth::False })
			{
				for (Truth b : { Truth::Unknown, Truth::True, Truth::False })
				{
					Fixture test(f.m_cfg);
					if (Truth::Unknown != a)
					{
						test.send(0, { { { "ready" }, Truth::True == a } });
					}
					if (Truth::Unknown != b)
					{
						test.send(0, { { { "identity" }, Truth::True == b } });
					}
					for (bool all : { true, false })
					{
						std::string node = std::string(all ? "{\"all\":[" : "{\"any\":[") + ready + "," + identity + "]}";
						Evaluation result = take(evaluate(take(compile(expression(node))), {}, test.view(0)));
						Truth decisive = all ? Truth::False : Truth::True;
						Truth expected = a == decisive || b == decisive ? decisive : a == b ? a
						                                                                    : Truth::Unknown;
						check(expected == result.m_root.m_truth && 2 == result.m_dependencies.m_versions.size());
					}
					Condition neg = take(compile(expression("{\"not\":{\"not\":" + ready + "}}")));
					check(a == take(evaluate(neg, {}, test.view(0))).m_root.m_truth);
				}
			}
			std::string ne = compareMass;
			ne.replace(ne.find("\"le\""), 4, "\"ne\"");
			check(Truth::Unknown == take(evaluate(take(compile(expression(ne))), {}, f.view(0))).m_root.m_truth);
			break;
		}
		case 21: {
			std::string deep = ready;
			for (int i = 0; i < 33; ++i)
			{
				deep = "{\"not\":" + deep + "}";
			}
			fails(compile(expression(deep)), "EXPRESSION_LIMIT");
			for (const char* node : { R"({"all":[]})", R"({"script":"x"})", R"({"pred":"Ready","args":[{"var":"x"}]})", R"({"pred":"Located","args":[{"entity":{"kind":"Zone","id":"x"}}]})", R"({"cmp":"eq","left":{"value":1,"unit":"kg"},"right":{"value":1,"unit":"m"}})" })
			{
				Result<Condition> result = compile(expression(node));
				check(!result.ok() && !result.error().m_path.empty());
			}
			fails(selectEntity({ { "Object", "a" }, { "Object", "b" } }), "AMBIGUOUS_TARGET");
			fails(selectEntity({}), "TARGET_NOT_FOUND");
			break;
		}
		case 22: {
			WorldSnapshot actual = f.view(0);
			_TyFacts prediction = *actual.m_facts;
			prediction[{ "Holding" }].set(Truth::True);
			check(Truth::True == prediction.at({ "Holding" }).truth());
			fails(f.m_sensor->ingest({ f.m_scope, 1, 0, 600, { { { "Holding" }, true } } }, 0), "UNAUTHORIZED_CHANNEL");
			check(Truth::Unknown == f.truth("Holding", 1));
			check(actual.m_revision == f.view(1).m_revision);
			check(Truth::Unknown == f.goal(1).m_root.m_truth);
			break;
		}
		}
	}

	void lifecycleCases(int number, Fixture& f)
	{
		WorldModel& model = f.m_model;
		switch (number)
		{
		case 23: {
			f.send(0, { mass(0.5) });
			Dependencies deps = f.evaluateMass(0).m_dependencies;
			f.send(1, { { { "ready" }, true } });
			check("CURRENT" == take(model.recheck(deps, 1)).m_status);
			f.send(2, { mass(0.5) });
			check("CHANGED" == take(model.recheck(deps, 2)).m_status);
			check("EXPIRED" == take(model.recheck(deps, 600)).m_status);
			break;
		}
		case 24: {
			f.frame(0, 0.5);
			f.frame(200, 0.5);
			ImpactToken token = f.release(210);
			check(Truth::Unknown == f.goal(210).m_root.m_truth);
			VerificationWindow window = take(model.beginVerification(token, 220, 800, 220));
			check("WAITING" == take(model.verify(window, f.m_goal, args, 220)).m_status);
			fails(f.m_sensor->ingest({ f.m_scope, 3, 220, 600, { { { "pose" }, point(0.5) } } }, 225), "BEFORE_FENCE");
			f.release(230);
			fails(model.beginVerification(token, 220, 800, 230), "WINDOW_SUPERSEDED");
			fails(model.verify(window, f.m_goal, args, 230), "WINDOW_SUPERSEDED");
			break;
		}
		case 25: {
			VerificationWindow window = take(model.beginVerification(f.release(1), 2, 300, 2));
			f.frame(100, 0.5);
			check("VERIFICATION_UNCERTAIN" == take(model.verify(window, f.m_goal, args, 300)).m_status);
			f.frame(301, 0.5);
			check(Truth::True == f.goal(301).m_root.m_truth);
			check("VERIFICATION_UNCERTAIN" == take(model.verify(window, f.m_goal, args, 301)).m_status);
			break;
		}
		case 26: {
			Fixture other(f.m_cfg);
			for (bool reverse : { false, true })
			{
				Fixture& test = reverse ? other : f;
				test.frame(900, 0.5, true, false, true, "jaw", reverse);
				VerificationWindow window = take(test.m_model.beginVerification(test.release(950), 1000, 1800, 1000));
				fails(test.m_sensor->ingest({ test.m_scope, 2, 990, 600, { { { "pose" }, point(0.5) } } }, 1010), "BEFORE_FENCE");
				test.frame(1050, 0.5, false, true, false, "jaw", reverse);
				test.frame(1250, 0.505, false, true, false, "jaw", reverse);
				check("VERIFIED" == take(test.m_model.verify(window, test.m_goal, args, 1250)).m_status);
				check(Truth::Unknown == test.goal(1650).m_root.m_truth);
			}
			check(*other.view(1650).m_facts == *f.view(1650).m_facts);
			check(other.m_model.drainChanges() == model.drainChanges());
			break;
		}
		case 27: {
			f.frame(0, 0.5);
			f.frame(200, 0.5);
			WorldSnapshot history = f.view(200);
			f.frame(400, 0.6);
			take(model.close(f.m_scope, 1000));
			fails(model.snapshot(1000), "INACTIVE");
			check(Truth::True == take(evaluate(f.m_goal, args, history)).m_root.m_truth);
			check(!take(history.explain({ "Stable", "delivery" })).m_evidence.empty());
			break;
		}
		case 28: {
			static_assert(!std::is_copy_constructible_v<WorldModel>);
			static_assert(std::is_abstract_v<WorldPort>);
			WorldPort& reader = model;
			check(Truth::Unknown == take(evaluate(f.m_goal, args, take(reader.snapshot(0)))).m_root.m_truth);
			break;
		}
		}
	}
}

int main(int argc, char** argv)
{
	int number = 0;
	if (3 != argc || !utility::to_number(argv[1], number) || number < 1 || number > 28)
	{
		return 2;
	}
	try
	{
		std::ifstream input(argv[2]);
		std::string json(std::istreambuf_iterator<char>(input), {});
		Fixture fixture(take(parseWorld(json)));
		if (number <= 11)
		{
			inputCases(number, fixture, json);
		}
		else if (number <= 22)
		{
			rulesCases(number, fixture);
		}
		else
		{
			lifecycleCases(number, fixture);
		}
		std::cout << "W" << number << " passed\n";
		return 0;
	}
	catch (const std::exception& err)
	{
		std::cerr << err.what() << "\n";
		return 1;
	}
}

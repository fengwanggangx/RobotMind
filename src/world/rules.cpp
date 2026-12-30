#include "geometry.h"
#include "state.h"
namespace robotmind::world
{
	Truth Fact::truth() const
	{
		const bool* value = std::get_if<bool>(&m_value);
		return nullptr == value ? Truth::Unknown : *value ? Truth::True
		                                                  : Truth::False;
	}

	void Fact::set(Truth value, const std::string& reason)
	{
		if (Truth::Unknown == value)
		{
			m_value = std::monostate{};
			m_reason = reason.empty() ? "MISSING" : reason;
		}
		else
		{
			m_value = Truth::True == value;
			m_reason.clear();
		}
	}

	void Fact::include(const Fact& fact)
	{
		if (fact.m_until.has_value() && (!m_until.has_value() || *fact.m_until < *m_until))
		{
			m_until = fact.m_until;
		}
		for (const auto& evidence : fact.m_evidence)
		{
			if (!container::with(m_evidence, evidence))
			{
				m_evidence.push_back(evidence);
			}
		}
		m_dependencies.insert(fact.m_dependencies.begin(), fact.m_dependencies.end());
		if (!fact.m_reason.empty() && ("MISSING" == m_reason || "CONFLICT" == fact.m_reason || "PENDING_VERIFICATION" == fact.m_reason))
		{
			m_reason = fact.m_reason;
		}
	}

	namespace
	{
		Truth both(Truth a, Truth b)
		{
			if (Truth::False == a || Truth::False == b)
			{
				return Truth::False;
			}
			return Truth::True == a && Truth::True == b ? Truth::True : Truth::Unknown;
		}

		double tolerance(const WorldConfig& cfg, const std::string& name)
		{
			double value = 0;
			container::try_vfind(cfg.m_tolerances, name, value);
			return value;
		}

		bool compatible(const WorldConfig& cfg, const FactKey& key, const _TyValue& a, const _TyValue& b)
		{
			double threshold = tolerance(cfg, key.m_symbol);
			if (std::holds_alternative<double>(a))
			{
				return std::abs(std::get<double>(a) - std::get<double>(b)) <= threshold;
			}
			if (std::holds_alternative<Pose>(a))
			{
				const Pose& x = std::get<Pose>(a);
				const Pose& y = std::get<Pose>(b);
				return distance(x, y) <= threshold && angle(x, y) <= tolerance(cfg, "angle");
			}
			return a == b;
		}

		bool convert(const WorldConfig& cfg, const _TyFacts& facts, Pose& pose, uint64_t sample, Fact& out)
		{
			while (pose.m_frame != cfg.m_frame)
			{
				const auto mIter = cfg.m_edges.find(pose.m_frame);
				if (cfg.m_edges.end() == mIter)
				{
					return false;
				}
				const Edge& edge = mIter->second;
				if (edge.m_dynamic)
				{
					FactKey key{ "transform", pose.m_frame };
					out.m_dependencies.insert(key);
					const auto transform = facts.find(key);
					if (facts.end() == transform)
					{
						return false;
					}
					const Fact& fact = transform->second;
					out.include(fact);
					const Pose* value = std::get_if<Pose>(&fact.m_value);
					if (nullptr == value || std::any_of(fact.m_evidence.begin(), fact.m_evidence.end(), [sample](const Evidence& ev)
					{
						return ev.m_sample != sample;
					}))
					{
						return false;
					}
					pose = compose(*value, pose);
				}
				else
				{
					pose = compose(edge.m_transform, pose);
				}
			}
			return validPose(pose);
		}

		void merge(const WorldConfig& cfg, const _TySlots& slots, _TyFacts& facts, uint64_t now, bool transforms)
		{
			for (const auto& [key, sources] : slots)
			{
				if (transforms != ("transform" == key.m_symbol) || sources.empty())
				{
					continue;
				}
				Fact& fact = facts[key];
				uint64_t newest = 0;
				bool conflict = false;
				for (const auto& [id, ev] : sources)
				{
					if (ev.m_until <= now)
					{
						fact.m_reason = "EXPIRED";
						continue;
					}
					Evidence evidence = ev;
					Pose* pose = std::get_if<Pose>(&evidence.m_value);
					if (nullptr != pose && !transforms && evidence.m_reason.empty() && !convert(cfg, facts, *pose, ev.m_sample, fact))
					{
						evidence.m_reason = "TRANSFORM_MISSING";
					}
					if (!fact.m_until.has_value() || ev.m_until < *fact.m_until)
					{
						fact.m_until = ev.m_until;
					}
					if (!evidence.m_reason.empty())
					{
						fact.m_reason = evidence.m_reason;
						fact.m_evidence.push_back(std::move(evidence));
						continue;
					}
					for (const auto& other : fact.m_evidence)
					{
						if (key == other.m_key && other.m_reason.empty() && !compatible(cfg, key, other.m_value, evidence.m_value))
						{
							conflict = true;
						}
					}
					if (std::holds_alternative<std::monostate>(fact.m_value) || ev.m_sample > newest)
					{
						newest = ev.m_sample;
						fact.m_value = evidence.m_value;
					}
					fact.m_evidence.push_back(std::move(evidence));
				}
				if (conflict)
				{
					fact.set(Truth::Unknown, "CONFLICT");
				}
				else if (!std::holds_alternative<std::monostate>(fact.m_value))
				{
					fact.m_reason.clear();
				}
			}
		}

		const Fact& use(_TyFacts& facts, Fact& out, const FactKey& key)
		{
			const Fact& input = facts[key];
			out.include(input);
			out.m_dependencies.insert(key);
			return input;
		}

		Fact detached(const WorldConfig& cfg, _TyFacts& facts)
		{
			Fact out;
			Truth free = cfg.m_tools.empty() ? Truth::Unknown : Truth::True;
			for (const auto& tool : cfg.m_tools)
			{
				Truth engaged = use(facts, out, { "engaged", tool }).truth();
				free = both(free, Truth::Unknown == engaged ? engaged : Truth::False == engaged ? Truth::True
				                                                                                : Truth::False);
			}
			out.set(free, out.m_reason);
			return out;
		}

		void locate(const WorldConfig& cfg, _TyFacts& facts)
		{
			Fact& located = facts[{ "Located" }];
			Truth identity = use(facts, located, { "identity" }).truth();
			const Fact& pose = use(facts, located, { "pose" });
			Truth known = std::holds_alternative<Pose>(pose.m_value) ? identity : both(identity, Truth::Unknown);
			if (container::with(facts, FactKey{ "visible" }))
			{
				Truth visible = use(facts, located, { "visible" }).truth();
				if (Truth::True != visible)
				{
					known = visible;
				}
			}
			located.set(known, located.m_reason);
			for (const auto& [id, zone] : cfg.m_zones)
			{
				Fact& at = facts[{ "At", id }];
				at.include(located);
				at.m_dependencies.insert({ "Located" });
				if (Truth::True != known)
				{
					continue;
				}
				std::optional<bool> inside;
				for (const auto& ev : pose.m_evidence)
				{
					if ("pose" != ev.m_key.m_symbol || !ev.m_reason.empty())
					{
						continue;
					}
					Pose origin{ {}, { 0, 0, 0, 1 }, zone.m_frame, cfg.m_calibration };
					if (!convert(cfg, facts, origin, ev.m_sample, at))
					{
						at.set(Truth::Unknown, "TRANSFORM_MISSING");
						break;
					}
					Pose local = relative(origin, std::get<Pose>(ev.m_value));
					bool pass = true;
					for (size_t i = 0; i < 3; ++i)
					{
						pass = pass && local.m_xyz[i] >= zone.m_min[i] && local.m_xyz[i] <= zone.m_max[i];
					}
					if (inside.has_value() && *inside != pass)
					{
						at.set(Truth::Unknown, "CONFLICT");
						break;
					}
					inside = pass;
					at.set(pass ? Truth::True : Truth::False);
				}
			}
		}

		_TyFacts base(const WorldConfig& cfg, const _TySlots& slots, uint64_t now, const std::map<FactKey, std::string>& invalid)
		{
			_TyFacts facts;
			for (const auto& [key, reason] : invalid)
			{
				facts[key].m_reason = reason;
			}
			merge(cfg, slots, facts, now, true);
			merge(cfg, slots, facts, now, false);
			locate(cfg, facts);
			return facts;
		}

		Truth supported(const Zone& zone, const std::string& id, const WorldConfig& cfg, _TyFacts& facts, Fact& out)
		{
			Truth at = use(facts, out, { "At", id }).truth();
			Truth support = use(facts, out, { "support", zone.m_surface }).truth();
			Fact free = detached(cfg, facts);
			out.include(free);
			return both(both(at, support), free.truth());
		}

		void stability(const WorldConfig& cfg, _TyFacts& facts, _TyFacts& first, _TyFacts& last, bool pair, bool interval)
		{
			for (const auto& [id, zone] : cfg.m_zones)
			{
				Fact& out = facts[{ "Stable", id }];
				Truth current = supported(zone, id, cfg, facts, out);
				if (Truth::False == current)
				{
					out.set(Truth::False);
					continue;
				}
				if (!pair || !interval || Truth::True != current)
				{
					out.set(Truth::Unknown, "MISSING" != out.m_reason ? out.m_reason : "NEED_SECOND_FRAME");
					continue;
				}
				Truth before = supported(zone, id, cfg, first, out);
				Truth after = supported(zone, id, cfg, last, out);
				if (Truth::True != both(before, after))
				{
					out.set(Truth::Unknown, out.m_reason);
					continue;
				}
				// Agreement within the pose tolerance need not imply agreement at the stability threshold.
				bool pass = false, fail = false;
				const Fact& firstPose = first.at({ "pose" });
				const Fact& lastPose = last.at({ "pose" });
				for (const auto& a : firstPose.m_evidence)
				{
					if ("pose" != a.m_key.m_symbol || !a.m_reason.empty())
					{
						continue;
					}
					for (const auto& b : lastPose.m_evidence)
					{
						if ("pose" != b.m_key.m_symbol || !b.m_reason.empty())
						{
							continue;
						}
						if (stable(std::get<Pose>(a.m_value), std::get<Pose>(b.m_value), cfg.m_stable_max_m))
						{
							pass = true;
						}
						else
						{
							fail = true;
						}
					}
				}
				if (pass && fail)
				{
					out.set(Truth::Unknown, "CONFLICT");
				}
				else
				{
					out.set(pass ? Truth::True : Truth::False);
				}
			}
		}

		bool relativeSample(_TyFacts& facts, const std::string& tool, Fact& out, Pose& delta)
		{
			Truth located = use(facts, out, { "Located" }).truth();
			Truth engaged = use(facts, out, { "engaged", tool }).truth();
			const Fact& tcp = use(facts, out, { "toolPose", tool });
			const Pose* pose = std::get_if<Pose>(&tcp.m_value);
			if (nullptr == pose || Truth::True != both(located, engaged))
			{
				return false;
			}
			delta = relative(*pose, std::get<Pose>(facts.at({ "pose" }).m_value));
			return true;
		}

		void holding(const WorldConfig& cfg, _TyFacts& facts, _TyFacts& first, _TyFacts& last, bool pair)
		{
			Fact free = detached(cfg, facts);
			Fact& carry = facts[{ "CarryFree" }];
			carry.include(free);
			Truth occupied = use(facts, carry, { "occupied" }).truth();
			Truth empty = Truth::Unknown == occupied ? occupied : Truth::False == occupied ? Truth::True
			                                                                               : Truth::False;
			carry.set(both(empty, free.truth()), carry.m_reason);
			Fact& held = facts[{ "Holding" }];
			held.include(free);
			size_t count = 0;
			bool unknown = cfg.m_tools.empty();
			for (const auto& tool : cfg.m_tools)
			{
				Truth engaged = facts[{ "engaged", tool }].truth();
				if (Truth::False == engaged)
				{
					continue;
				}
				Pose a, b;
				if (!pair || Truth::True != engaged || Truth::True != use(facts, held, { "Located" }).truth() || !std::holds_alternative<Pose>(use(facts, held, { "toolPose", tool }).m_value) || !relativeSample(first, tool, held, a) || !relativeSample(last, tool, held, b))
				{
					unknown = true;
					continue;
				}
				if (distance(a, b) <= cfg.m_relative && angle(a, b) <= cfg.m_angle)
				{
					++count;
				}
			}
			held.set(count > 0 ? Truth::True : unknown ? Truth::Unknown
			                                           : Truth::False,
			    held.m_reason);
			if (count > 1 || (Truth::True == held.truth() && Truth::True == empty))
			{
				held.include(carry);
				carry.include(held);
				held.set(Truth::Unknown, "INCONSISTENT");
				carry.set(Truth::Unknown, "INCONSISTENT");
			}
		}
	}

	_TyFacts derive(const WorldState& state)
	{
		const WorldSnapshot& view = state.m_view;
		const WorldConfig& cfg = *view.m_config;
		_TyFacts facts = base(cfg, state.m_slots, view.m_now, state.m_invalid);
		static const std::map<std::string, std::string> aliases{ { "Mass", "mass" }, { "Width", "width" }, { "Ready", "ready" }, { "Graspable", "graspable" }, { "Suctionable", "suctionable" }, { "IdentityConsistent", "identity" } };
		for (const auto& [name, channel] : aliases)
		{
			Fact& out = facts[{ name }];
			out = facts[{ channel }];
			out.m_dependencies.insert({ channel });
		}
		for (const auto& id : cfg.m_surfaces)
		{
			Fact& out = facts[{ "SupportedBy", id }];
			out = facts[{ "support", id }];
			out.m_dependencies.insert({ "support", id });
		}
		for (const auto& [id, zone] : cfg.m_zones)
		{
			facts[{ "PlacementAllowed", id }].set(zone.m_allowed ? Truth::True : Truth::False);
		}
		bool pair = 2 == state.m_frames.size() && state.m_frames.back().m_sealed;
		_TyFacts first, last;
		bool interval = false;
		if (pair)
		{
			const Frame& a = state.m_frames.front();
			const Frame& b = state.m_frames.back();
			first = base(cfg, a.m_slots, view.m_now, {});
			last = base(cfg, b.m_slots, view.m_now, {});
			interval = b.m_sample - a.m_sample >= cfg.m_stable_min_ms;
		}
		holding(cfg, facts, first, last, pair);
		stability(cfg, facts, first, last, pair, interval);
		for (const auto& [key, old] : *view.m_facts)
		{
			if (!container::with(facts, key))
			{
				facts[key].m_reason = "EXPIRED";
			}
		}
		return facts;
	}
}

#include "state.h"
#include <limits>

namespace robotmind::world
{
	namespace
	{
		constexpr uint64_t limit = std::numeric_limits<uint64_t>::max();
		const _TyNames channels{ "identity", "visible", "pose", "support", "occupied", "engaged", "toolPose", "ready", "mass", "width", "graspable", "suctionable", "transform" };
		const _TyNames grip{ "occupied", "engaged" };
		const _TyNames motion{ "pose", "support", "toolPose" };

		bool affects(ImpactKind kind, const std::string& name)
		{
			return (ImpactKind::Move != kind && container::with(grip, name)) || (ImpactKind::Grip != kind && container::with(motion, name));
		}

		bool validItem(const WorldConfig& cfg, const Observation& item)
		{
			const FactKey& key = item.m_key;
			if (!container::with(channels, key.m_symbol) || !validKey(cfg, key))
			{
				return false;
			}
			if (!item.m_missing.empty())
			{
				return std::holds_alternative<std::monostate>(item.m_value);
			}
			if ("mass" == key.m_symbol || "width" == key.m_symbol)
			{
				const double* value = std::get_if<double>(&item.m_value);
				return nullptr != value && std::isfinite(*value) && *value > 0 && ("mass" == key.m_symbol ? "kg" : "m") == item.m_unit;
			}
			if (!item.m_unit.empty())
			{
				return false;
			}
			if ("pose" == key.m_symbol || "toolPose" == key.m_symbol || "transform" == key.m_symbol)
			{
				const Pose* pose = std::get_if<Pose>(&item.m_value);
				return nullptr != pose && validPose(*pose) && ("transform" != key.m_symbol || cfg.m_edges.at(key.m_id).m_transform.m_frame == pose->m_frame);
			}
			return std::holds_alternative<bool>(item.m_value);
		}

		class Sink final : public ObservationPort
		{
			std::weak_ptr<WorldState> m_state;
			std::string m_id;
			uint64_t m_generation;

		public:
			Sink(const std::shared_ptr<WorldState>& state, const std::string& id, uint64_t generation) : m_state(state), m_id(id), m_generation(generation)
			{
			}

			Result<uint64_t> ingest(const ObservationBatch& batch, uint64_t now) override
			{
				std::shared_ptr<WorldState> state = m_state.lock();
				if (nullptr == state)
				{
					return Error("SCOPE_MISMATCH", "Inactive port");
				}
				return state->ingest(m_id, m_generation, batch, now);
			}
		};
	}

	bool validPose(const Pose& pose)
	{
		double norm = 0;
		for (double x : pose.m_xyz)
		{
			if (!std::isfinite(x))
			{
				return false;
			}
		}
		for (double x : pose.m_rotation)
		{
			norm += x * x;
		}
		return !pose.m_frame.empty() && std::abs(std::sqrt(norm) - 1) <= 1e-6;
	}

	bool validKey(const WorldConfig& cfg, const FactKey& key)
	{
		const std::string& name = key.m_symbol;
		const std::string& id = key.m_id;
		if ("At" == name || "Stable" == name || "PlacementAllowed" == name)
		{
			return container::with(cfg.m_zones, id);
		}
		if ("support" == name || "SupportedBy" == name)
		{
			return container::with(cfg.m_surfaces, id);
		}
		if ("toolPose" == name || "engaged" == name)
		{
			return container::with(cfg.m_tools, id);
		}
		if ("transform" == name)
		{
			return container::with(cfg.m_edges, id) && cfg.m_edges.at(id).m_dynamic;
		}
		static const _TyNames symbols{ "Located", "Ready", "IdentityConsistent", "Holding", "CarryFree", "Mass", "Width", "Graspable", "Suctionable" };
		return id.empty() && (container::with(channels, name) || container::with(symbols, name));
	}

	Result<Unit> validate(const WorldConfig& cfg)
	{
		if (cfg.m_object.empty() || cfg.m_frame.empty() || 0 == cfg.m_revision || 0 == cfg.m_calibration || 0 == cfg.m_stable_min_ms || cfg.m_max_gap < cfg.m_stable_min_ms || !std::isfinite(cfg.m_stable_max_m) || cfg.m_stable_max_m < 0 || !std::isfinite(cfg.m_relative) || cfg.m_relative < 0 || !std::isfinite(cfg.m_angle) || cfg.m_angle < 0 || container::with(cfg.m_surfaces, "") || container::with(cfg.m_tools, ""))
		{
			return Error("INVALID_CONFIG", "Invalid scene or threshold", "$.rules");
		}
		for (const auto& [id, edge] : cfg.m_edges)
		{
			if (id.empty() || cfg.m_frame == id || !validPose(edge.m_transform) || cfg.m_calibration != edge.m_transform.m_calibration)
			{
				return Error("INVALID_CONFIG", "Invalid transform", "$.edges." + id);
			}
			std::string parent = id;
			for (size_t depth = 0; cfg.m_frame != parent; ++depth)
			{
				const auto mIter = cfg.m_edges.find(parent);
				if (depth >= cfg.m_edges.size() || cfg.m_edges.end() == mIter)
				{
					return Error("INVALID_CONFIG", "Cycle or missing parent", "$.edges." + id);
				}
				parent = mIter->second.m_transform.m_frame;
			}
		}
		for (const auto& [id, zone] : cfg.m_zones)
		{
			std::string path = "$.zones." + id;
			if (id.empty() || !container::with(cfg.m_surfaces, zone.m_surface) || (cfg.m_frame != zone.m_frame && !container::with(cfg.m_edges, zone.m_frame)))
			{
				return Error("INVALID_CONFIG", "Missing zone reference", path);
			}
			for (size_t i = 0; i < 3; ++i)
			{
				if (!std::isfinite(zone.m_min[i]) || !std::isfinite(zone.m_max[i]) || zone.m_min[i] > zone.m_max[i])
				{
					return Error("INVALID_CONFIG", "Invalid bounds", path);
				}
			}
		}
		for (const auto& [id, source] : cfg.m_sources)
		{
			std::string path = "$.sources." + id;
			if (id.empty() || source.m_channels.empty() || 0 == source.m_generation || 0 == source.m_max_ttl || !std::isfinite(source.m_min_confidence) || source.m_min_confidence < 0 || source.m_min_confidence > 1)
			{
				return Error("INVALID_CONFIG", "Invalid source", path);
			}
			for (const auto& name : source.m_channels)
			{
				if (!container::with(channels, name) || (source.m_primary && source.m_max_ttl <= cfg.m_stable_min_ms && ("pose" == name || "identity" == name || "support" == name || "engaged" == name)))
				{
					return Error("INVALID_CONFIG", "Invalid channel or insufficient TTL", path + "." + name);
				}
			}
		}
		for (const auto& [name, value] : cfg.m_tolerances)
		{
			if (("angle" != name && !container::with(channels, name)) || !std::isfinite(value) || value < 0)
			{
				return Error("INVALID_CONFIG", "Invalid tolerance", "$.tolerances." + name);
			}
		}
		return Unit{};
	}

	const Fact& WorldSnapshot::find(const FactKey& key) const&
	{
		static const Fact missing;
		const auto mIter = m_facts->find(key);
		return m_facts->end() == mIter ? missing : mIter->second;
	}

	Result<Fact> WorldSnapshot::explain(const FactKey& key) const
	{
		if (!validKey(*m_config, key))
		{
			return Error("INVALID_KEY", "Illegal query", key.m_symbol, key.m_id);
		}
		return find(key);
	}

	void WorldState::publish()
	{
		_TyFacts facts = derive(*this);
		ChangeSet changes{ m_view.m_scope, m_view.m_revision };
		m_view.m_next.reset();
		for (auto& [key, fact] : facts)
		{
			const Fact& old = m_view.find(key);
			// A registered but never observed key retains the missing-value version.
			if (0 == old.m_revision && fact.m_evidence.empty() && "MISSING" == fact.m_reason)
			{
				continue;
			}
			fact.m_revision = old.m_revision;
			if (fact != old)
			{
				fact.m_revision = m_view.m_revision + 1;
				bool recheck = ("CONFLICT" == fact.m_reason || "INCONSISTENT" == fact.m_reason) && old.m_reason != fact.m_reason;
				changes.m_changes.push_back({ key, old.m_revision, fact.m_revision, fact.m_reason, recheck });
			}
			if (fact.m_until.has_value() && (!m_view.m_next.has_value() || *fact.m_until < *m_view.m_next))
			{
				m_view.m_next = fact.m_until;
			}
		}
		if (!changes.m_changes.empty())
		{
			changes.m_revision = ++m_view.m_revision;
			m_view.m_facts = std::make_shared<const _TyFacts>(std::move(facts));
			m_events.push_back(std::move(changes));
		}
	}

	Result<ChangeSet> WorldState::advance(uint64_t now)
	{
		if (m_events.size() >= 4096)
		{
			return Error("EVENT_OVERFLOW", "Drain pending changes before advancing");
		}
		if (now < m_view.m_now)
		{
			return Error("TIME_REGRESSION", "Virtual time moved backwards");
		}
		ChangeSet result{ m_view.m_scope, m_view.m_revision };
		while (m_view.m_next.has_value() && *m_view.m_next <= now)
		{
			if (limit == m_view.m_revision)
			{
				return Error("OVERFLOW", "Revision exhausted");
			}
			m_view.m_now = *m_view.m_next;
			for (auto& [key, sources] : m_slots)
			{
				if (0 != std::erase_if(sources, [this](const auto& entry)
				{
					return entry.second.m_until <= m_view.m_now;
				}) &&
				    sources.empty())
				{
					m_invalid[key] = "EXPIRED";
				}
			}
			uint64_t previous = m_view.m_revision;
			publish();
			if (previous != m_view.m_revision)
			{
				const auto& changes = m_events.back().m_changes;
				result.m_changes.insert(result.m_changes.end(), changes.begin(), changes.end());
			}
		}
		m_view.m_now = now;
		result.m_revision = m_view.m_revision;
		return result;
	}

	Result<uint64_t> WorldState::ingest(const std::string& id, uint64_t generation, const ObservationBatch& batch, uint64_t now)
	{
		Result<ChangeSet> advanced = advance(now);
		if (!advanced.ok())
		{
			return advanced.error();
		}
		const WorldConfig& cfg = *m_view.m_config;
		if (batch.m_scope != m_view.m_scope)
		{
			return Error("SCOPE_MISMATCH", "Stale scope");
		}
		if (generation != m_generations.at(id))
		{
			return Error("STALE_SOURCE", "Retired source", id);
		}
		const Source& source = cfg.m_sources.at(id);
		if (batch.m_items.empty() || 0 == batch.m_seq || !std::isfinite(batch.m_confidence) || batch.m_confidence < 0 || batch.m_confidence > 1)
		{
			return Error("INVALID_OBSERVATION", "Invalid batch", id);
		}
		ObservationBatch input = batch;
		std::set<FactKey> keys;
		size_t index = 0;
		for (auto& item : input.m_items)
		{
			std::string path = "items[" + std::to_string(index++) + "]";
			if (!container::with(source.m_channels, item.m_key.m_symbol))
			{
				return Error("UNAUTHORIZED_CHANNEL", "Source cannot write channel", path, id);
			}
			if (!keys.insert(item.m_key).second || !validItem(cfg, item))
			{
				return Error("INVALID_OBSERVATION", "Invalid item", path, id);
			}
			Pose* pose = std::get_if<Pose>(&item.m_value);
			if (nullptr != pose)
			{
				double norm = 0;
				for (double x : pose->m_rotation)
				{
					norm += x * x;
				}
				for (double& x : pose->m_rotation)
				{
					x /= std::sqrt(norm);
				}
			}
		}
		std::sort(input.m_items.begin(), input.m_items.end(), [](const Observation& a, const Observation& b)
		{
			return a.m_key < b.m_key;
		});
		Watermark& last = m_watermarks[id];
		if (batch.m_seq < last.m_batch.m_seq)
		{
			return Error("OUT_OF_ORDER", "Sequence regressed", id);
		}
		if (batch.m_seq == last.m_batch.m_seq)
		{
			if (input == last.m_batch)
			{
				return last.m_revision;
			}
			return Error("SEQUENCE_CONFLICT", "Payload changed", id);
		}
		uint64_t sample = batch.m_aligned ? batch.m_sample : now;
		if (batch.m_aligned && sample < last.m_time)
		{
			return Error("OUT_OF_ORDER", "Sampling time regressed", id);
		}
		if (sample > now)
		{
			return Error("FUTURE_SAMPLE", "Future sample", id);
		}
		if (0 == batch.m_ttl || batch.m_ttl > source.m_max_ttl || limit - sample < batch.m_ttl)
		{
			return Error("INVALID_TTL", "Invalid deadline", id);
		}
		uint64_t until = sample + batch.m_ttl;
		if (now >= until)
		{
			return Error("EXPIRED", "Expired sample", id);
		}
		if (limit == m_view.m_revision)
		{
			return Error("OVERFLOW", "Revision exhausted");
		}
		for (const auto& key : keys)
		{
			const auto mIter = m_barriers.find(key.m_symbol);
			if (m_barriers.end() != mIter)
			{
				const Attempt& attempt = m_attempts.at(mIter->second);
				if (!attempt.m_window.has_value() || sample <= attempt.m_window->m_after)
				{
					return Error("BEFORE_FENCE", "No post-impact evidence", key.m_symbol);
				}
			}
		}
		if (source.m_primary)
		{
			bool gap = 0 != last.m_batch.m_seq && batch.m_seq - last.m_batch.m_seq > 1;
			if (batch.m_round.has_value())
			{
				const Round& round = *batch.m_round;
				uint64_t sealed = 0;
				if (container::try_vfind(m_sealed, round.m_stream, sealed) && round.m_frame <= sealed)
				{
					return Error("STALE_FRAME", "Frame already sealed");
				}
				if (round.m_stream.empty() || round.m_track.empty() || 0 == round.m_frame || !batch.m_aligned)
				{
					return Error("INVALID_ROUND", "Invalid frame metadata");
				}
				if (!m_frames.empty())
				{
					const Frame& prev = m_frames.back();
					bool same = round == prev.m_round;
					if ((same && (prev.m_sealed || sample != prev.m_sample)) || (!same && (sample <= prev.m_sample || (round.m_stream == prev.m_round.m_stream && round.m_frame <= prev.m_round.m_frame))))
					{
						return Error("STALE_FRAME", "Closed or inconsistent frame");
					}
					if (same && gap)
					{
						while (m_frames.size() > 1)
						{
							m_frames.pop_front();
						}
						gap = false;
					}
					gap = gap || (!same && (!prev.m_sealed || round.m_track != prev.m_round.m_track || round.m_stream != prev.m_round.m_stream || 1 != round.m_frame - prev.m_round.m_frame || sample - prev.m_sample > cfg.m_max_gap));
				}
				if (gap)
				{
					m_frames.clear();
				}
				if (m_frames.empty() || round != m_frames.back().m_round)
				{
					m_frames.push_back({ round, sample });
				}
				while (m_frames.size() > 2)
				{
					m_frames.pop_front();
				}
			}
			else if (gap || std::any_of(keys.begin(), keys.end(), [](const FactKey& key)
			{
				return affects(ImpactKind::Release, key.m_symbol) || "identity" == key.m_symbol || "transform" == key.m_symbol;
			}))
			{
				m_frames.clear();
			}
			index = 0;
			for (const auto& item : input.m_items)
			{
				Evidence evidence{ id, generation, batch.m_seq, index++, sample, until, item.m_key, item.m_value, item.m_missing, batch.m_round };
				if (!batch.m_aligned)
				{
					evidence.m_reason = "CLOCK_UNALIGNED";
				}
				else if (batch.m_confidence < source.m_min_confidence)
				{
					evidence.m_reason = "LOW_CONFIDENCE";
				}
				const Pose* pose = std::get_if<Pose>(&item.m_value);
				if (nullptr != pose && cfg.m_calibration != pose->m_calibration)
				{
					evidence.m_reason = "CALIBRATION_MISMATCH";
				}
				if (batch.m_round.has_value())
				{
					m_frames.back().m_slots[item.m_key][id] = evidence;
				}
				m_slots[item.m_key][id] = std::move(evidence);
				m_invalid.erase(item.m_key);
			}
			publish();
		}
		if (batch.m_aligned)
		{
			last.m_time = sample;
		}
		last.m_batch = std::move(input);
		last.m_revision = m_view.m_revision;
		return last.m_revision;
	}

	Result<WorldSnapshot> WorldModel::activate(const WorldScope& scope, const WorldConfig& cfg, uint64_t now)
	{
		Result<Unit> checked = validate(cfg);
		if (!checked.ok())
		{
			return checked.error();
		}
		if (0 == scope.m_session || 0 == scope.m_epoch || scope.m_body.empty() || scope.m_config.empty() || scope.m_revision != cfg.m_revision || container::with(m_seen, scope))
		{
			return Error("SCOPE_MISMATCH", "Invalid or reused scope");
		}
		if (nullptr != m_state && scope.m_session == m_state->m_view.m_scope.m_session && now < m_state->m_view.m_now)
		{
			return Error("TIME_REGRESSION", "Activation time regressed");
		}
		std::shared_ptr<WorldState> state = std::make_shared<WorldState>();
		std::shared_ptr<WorldConfig> normalized = std::make_shared<WorldConfig>(cfg);
		for (auto& [id, edge] : normalized->m_edges)
		{
			double norm = 0;
			for (double x : edge.m_transform.m_rotation)
			{
				norm += x * x;
			}
			for (double& x : edge.m_transform.m_rotation)
			{
				x /= std::sqrt(norm);
			}
		}
		state->m_view = { scope, now, 0, std::move(normalized), std::make_shared<const _TyFacts>() };
		for (const auto& [id, source] : cfg.m_sources)
		{
			state->m_generations[id] = source.m_generation;
		}
		state->publish();
		if (0 == state->m_view.m_revision)
		{
			state->m_view.m_revision = 1;
		}
		m_seen.insert(scope);
		m_state = std::move(state);
		return m_state->m_view;
	}

	Result<ChangeSet> WorldModel::tick(uint64_t now)
	{
		if (nullptr == m_state)
		{
			return Error("INACTIVE", "World is closed");
		}
		return m_state->advance(now);
	}

	Result<WorldSnapshot> WorldModel::snapshot(uint64_t now)
	{
		Result<ChangeSet> result = tick(now);
		if (!result.ok())
		{
			return result.error();
		}
		return m_state->m_view;
	}

	Result<Unit> WorldModel::close(const WorldScope& scope, uint64_t now)
	{
		Result<WorldSnapshot> view = snapshot(now);
		if (!view.ok())
		{
			return view.error();
		}
		if (scope != view.value().m_scope)
		{
			return Error("SCOPE_MISMATCH", "Wrong scope");
		}
		m_state.reset();
		return Unit{};
	}

	Result<std::unique_ptr<ObservationPort>> WorldModel::connect(const std::string& id, uint64_t generation)
	{
		if (nullptr == m_state || !container::with(m_state->m_generations, id) || generation != m_state->m_generations.at(id))
		{
			return Error("STALE_SOURCE", "Unknown source or generation", id);
		}
		return std::unique_ptr<ObservationPort>(std::make_unique<Sink>(m_state, id, generation));
	}

	Result<ChangeSet> WorldModel::revoke(const std::string& id, uint64_t generation, uint64_t now)
	{
		Result<ChangeSet> advanced = tick(now);
		if (!advanced.ok())
		{
			return advanced.error();
		}
		WorldState& state = *m_state;
		if (!container::with(state.m_generations, id) || state.m_generations.at(id) != generation)
		{
			return Error("STALE_SOURCE", "Wrong generation", id);
		}
		uint64_t revision = state.m_view.m_revision;
		if (limit == generation || limit == revision)
		{
			return Error("OVERFLOW", "Generation exhausted");
		}
		++state.m_generations.at(id);
		state.m_watermarks.erase(id);
		for (auto& [key, sources] : state.m_slots)
		{
			if (0 != sources.erase(id))
			{
				if (sources.empty())
				{
					state.m_invalid[key] = "REVOKED";
				}
				for (auto& frame : state.m_frames)
				{
					frame.m_slots[key].erase(id);
				}
			}
		}
		state.publish();
		if (revision != state.m_view.m_revision)
		{
			return state.m_events.back();
		}
		return ChangeSet{ state.m_view.m_scope, revision };
	}

	Result<uint64_t> WorldModel::sealFrame(const WorldScope& scope, const Round& round, uint64_t now)
	{
		Result<ChangeSet> advanced = tick(now);
		if (!advanced.ok())
		{
			return advanced.error();
		}
		WorldState& state = *m_state;
		if (scope != state.m_view.m_scope || state.m_frames.empty() || round != state.m_frames.back().m_round)
		{
			return Error("STALE_FRAME", "No matching frame");
		}
		if (!state.m_frames.back().m_sealed)
		{
			if (limit == state.m_view.m_revision)
			{
				return Error("OVERFLOW", "Revision exhausted");
			}
			state.m_frames.back().m_sealed = true;
			state.m_sealed[round.m_stream] = round.m_frame;
			state.publish();
		}
		return state.m_view.m_revision;
	}

	Result<DependencyReport> WorldModel::recheck(const Dependencies& deps, uint64_t now)
	{
		Result<WorldSnapshot> current = snapshot(now);
		if (!current.ok())
		{
			return current.error();
		}
		const WorldSnapshot& view = current.value();
		DependencyReport report{ "CURRENT" };
		if (view.m_scope != deps.m_scope)
		{
			report.m_status = "SCOPE_CHANGED";
			return report;
		}
		for (const auto& [key, revision] : deps.m_versions)
		{
			if (view.find(key).m_revision != revision)
			{
				report.m_keys.push_back(key);
			}
		}
		if (deps.m_until.has_value() && now >= *deps.m_until)
		{
			report.m_status = "EXPIRED";
		}
		else if (!report.m_keys.empty())
		{
			report.m_status = "CHANGED";
		}
		return report;
	}

	Result<ImpactToken> WorldModel::invalidate(const Impact& impact, uint64_t now)
	{
		Result<ChangeSet> advanced = tick(now);
		if (!advanced.ok())
		{
			return advanced.error();
		}
		WorldState& state = *m_state;
		const WorldConfig& cfg = *state.m_view.m_config;
		if (impact.m_scope != state.m_view.m_scope || impact.m_attempt.empty() || impact.m_command.empty() || !container::with(cfg.m_tools, impact.m_tool))
		{
			return Error("INVALID_IMPACT", "Invalid impact");
		}
		if (limit == state.m_attempt || limit == state.m_view.m_revision)
		{
			return Error("OVERFLOW", "Impact exhausted");
		}
		uint64_t id = ++state.m_attempt;
		state.m_attempts.emplace(id, Attempt{ impact, now });
		for (const auto& name : channels)
		{
			if (affects(impact.m_kind, name))
			{
				state.m_barriers[name] = id;
			}
		}
		for (auto& [key, sources] : state.m_slots)
		{
			if (affects(impact.m_kind, key.m_symbol))
			{
				sources.clear();
				state.m_invalid[key] = "PENDING_VERIFICATION";
			}
		}
		state.m_frames.clear();
		state.publish();
		return ImpactToken{ impact.m_scope, id };
	}

	Result<VerificationWindow> WorldModel::beginVerification(const ImpactToken& token, uint64_t after, uint64_t deadline, uint64_t now)
	{
		Result<WorldSnapshot> view = snapshot(now);
		if (!view.ok())
		{
			return view.error();
		}
		WorldState& state = *m_state;
		if (token.m_scope != view.value().m_scope || !container::with(state.m_attempts, token.m_id))
		{
			return Error("INVALID_TOKEN", "Unknown impact");
		}
		Attempt& attempt = state.m_attempts.at(token.m_id);
		for (const auto& [name, id] : state.m_barriers)
		{
			if (affects(attempt.m_impact.m_kind, name) && token.m_id != id)
			{
				return Error("WINDOW_SUPERSEDED", "Impact replaced");
			}
		}
		VerificationWindow window{ token, after, deadline };
		if (attempt.m_window.has_value() && *attempt.m_window != window)
		{
			return Error("FENCE_CONFLICT", "Boundary changed");
		}
		if (after < attempt.m_at || after > now || deadline <= after)
		{
			return Error("INVALID_FENCE", "Invalid verification interval");
		}
		attempt.m_window = window;
		return window;
	}

	Result<VerificationReport> WorldModel::verify(const VerificationWindow& window, const Condition& post, const _TyBindings& args, uint64_t now)
	{
		Result<WorldSnapshot> view = snapshot(now);
		if (!view.ok())
		{
			return view.error();
		}
		WorldState& state = *m_state;
		uint64_t id = window.m_token.m_id;
		if (!container::with(state.m_attempts, id) || state.m_attempts.at(id).m_window != window)
		{
			return Error("INVALID_TOKEN", "Unknown window");
		}
		Attempt& attempt = state.m_attempts.at(id);
		if (attempt.m_result.has_value())
		{
			return *attempt.m_result;
		}
		Result<VerificationWindow> checked = beginVerification(window.m_token, window.m_after, window.m_deadline, now);
		if (!checked.ok())
		{
			return checked.error();
		}
		VerificationReport report{ "VERIFICATION_UNCERTAIN" };
		if (now < window.m_deadline)
		{
			Result<Evaluation> result = evaluate(post, args, view.value(), window.m_after, attempt.m_impact.m_tool);
			if (!result.ok())
			{
				return result.error();
			}
			report.m_evaluation = std::move(result).value();
			Truth truth = report.m_evaluation.m_root.m_truth;
			report.m_status = Truth::True == truth ? "VERIFIED" : Truth::False == truth ? "CONTRADICTED"
			                                                                            : "WAITING";
			if (Truth::Unknown == truth)
			{
				return report;
			}
		}
		attempt.m_result = report;
		return report;
	}

	std::vector<ChangeSet> WorldModel::drainChanges()
	{
		std::vector<ChangeSet> events;
		if (nullptr != m_state)
		{
			events.swap(m_state->m_events);
		}
		return events;
	}
}

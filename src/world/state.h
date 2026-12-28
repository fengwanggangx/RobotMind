#pragma once
#include <deque>
#include <robotmind/world/model.h>

namespace robotmind::world
{
	using _TySlots = std::map<FactKey, std::map<std::string, Evidence>>;
	struct Watermark
	{
		ObservationBatch m_batch;
		uint64_t m_time{}, m_revision{};
	};

	struct Frame
	{
		Round m_round;
		uint64_t m_sample{};
		_TySlots m_slots;
		bool m_sealed{};
	};

	struct Attempt
	{
		Impact m_impact;
		uint64_t m_at{};
		std::optional<VerificationWindow> m_window;
		std::optional<VerificationReport> m_result;
	};

	struct WorldState
	{
		WorldSnapshot m_view;
		_TySlots m_slots;
		std::deque<Frame> m_frames;
		std::map<std::string, uint64_t> m_sealed;
		std::map<std::string, Watermark> m_watermarks;
		std::map<std::string, uint64_t> m_generations;
		std::map<FactKey, std::string> m_invalid;
		std::map<std::string, uint64_t> m_barriers;
		std::map<uint64_t, Attempt> m_attempts;
		uint64_t m_attempt{};
		std::vector<ChangeSet> m_events;

		void publish();
		Result<ChangeSet> advance(uint64_t now);
		Result<uint64_t> ingest(const std::string& id, uint64_t generation, const ObservationBatch& batch, uint64_t now);
	};

	bool validPose(const Pose& pose);
	bool validKey(const WorldConfig& cfg, const FactKey& key);
	_TyFacts derive(const WorldState& state);
}

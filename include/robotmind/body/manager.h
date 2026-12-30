#pragma once
#include <robotmind/body/body.h>

namespace robotmind
{
	// Single-writer simulation. Returned Body values own their immutable read view.
	class BodyManager
	{
		std::map<BodyId, Body> m_bodies;
		std::optional<BodyId> m_active;
		uint64_t m_epoch{ 0 };
		std::set<std::string> m_allowed_sources{ "simulator" };
		Result<Unit> checkIdle() const;

	public:
		explicit BodyManager(std::set<std::string> allowedSources = { "simulator" }) : m_allowed_sources(std::move(allowedSources))
		{
		}

		Result<BodyId> registerBody(Body&& body);
		Result<BodyId> loadBody(const std::filesystem::path& path);
		Result<Unit> unloadBody(const BodyId& id);
		Result<Unit> deactivateBody();
		Result<Body> switchBody(const BodyId& id);
		Result<Body> activateBody(const BodyId& id);

		bool hasActiveBody() const
		{
			return m_active.has_value();
		}

		std::vector<Body> getBodies() const;
		Result<Body> getActiveBody() const;
		Result<Body> getBody(const BodyId& id) const;

		Result<Body> getActiveSnapshot() const
		{
			return getActiveBody();
		}

		Result<Unit> applyStateUpdate(const StateUpdate& update);
	};
}

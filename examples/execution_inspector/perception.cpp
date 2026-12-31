#include "perception.h"

namespace robotmind::demo
{
	PerceptionRoutes::PerceptionRoutes(const CapabilityQuery& query, _TyEndpointFactory&& factory)
	{
		bool capture = false, observe = false;
		for (const auto& [key, entry] : query.entries())
		{
			const DefinitionKey& operation = entry.m_definition.getKey();
			if ("camera.capture" != operation.m_name && "scene.observe" != operation.m_name)
			{
				continue;
			}
			InstanceHandle instance{ query.scope(), key };
			std::unique_ptr<PerceptionEndpoint> endpoint = factory(instance, operation);
			if (nullptr == endpoint)
			{
				throw Error("MISSING_ENDPOINT", operation.m_name, key.m_provider_id, key.m_export_id);
			}
			if (instance != endpoint->instance() || operation != endpoint->operation())
			{
				throw Error("ENDPOINT_MISMATCH", operation.m_name, key.m_provider_id, key.m_export_id);
			}
			capture |= "camera.capture" == operation.m_name;
			observe |= "scene.observe" == operation.m_name;
			m_endpoints.emplace(key, std::move(endpoint));
		}
		if (!capture || !observe)
		{
			throw Error("MISSING_ENDPOINT", capture ? "scene.observe" : "camera.capture");
		}
	}

	PerceptionEndpoint* PerceptionRoutes::resolve(const execution::Command& cmd) const
	{
		const InstanceHandle& handle = cmd.m_identity.m_endpoint;
		const auto mIter = m_endpoints.find(handle.m_key);
		if (m_endpoints.end() == mIter || handle != mIter->second->instance() || cmd.m_operation != mIter->second->operation())
		{
			return nullptr;
		}
		return mIter->second.get();
	}

	void PerceptionRoutes::reset()
	{
		for (auto& [key, endpoint] : m_endpoints)
		{
			endpoint->reset();
		}
	}
}

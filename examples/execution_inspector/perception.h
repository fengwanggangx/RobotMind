#pragma once
#include <functional>
#include <robotmind/ports/perception.h>

namespace robotmind::demo
{
	using execution::PerceptionEndpoint;
	using _TyEndpointFactory = std::function<std::unique_ptr<PerceptionEndpoint>(const InstanceHandle&, const DefinitionKey&)>;

	class PerceptionRoutes
	{
		std::map<InstanceKey, std::unique_ptr<PerceptionEndpoint>, KeyOrder> m_endpoints;

	public:
		void reset();
		PerceptionEndpoint* resolve(const execution::Command& cmd) const;
		PerceptionRoutes(const CapabilityQuery& query, _TyEndpointFactory&& factory);
	};
}

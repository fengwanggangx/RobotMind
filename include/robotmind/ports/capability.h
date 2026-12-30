#pragma once
#include <memory>
#include <robotmind/domain/capability.h>

namespace robotmind
{
	// The query owns the immutable snapshot backing these references.
	struct CapabilityView
	{
		const InstanceKey& m_key;
		const CapabilityDefinition& m_definition;
		const std::map<std::string, BoundDevice>& m_devices;
		const std::map<std::string, EffectiveLimit>& m_limits;
		const std::map<std::string, Access>& m_resources;
		const Assessment& m_assessment;
	};
	using _TyCapabilities = std::map<InstanceKey, CapabilityView, KeyOrder>;

	class CapabilityQuery
	{
	public:
		virtual ~CapabilityQuery() = default;
		virtual bool ready() const = 0;
		virtual uint64_t now() const = 0;
		virtual uint64_t revision() const = 0;
		virtual const RegistryScope& scope() const = 0;
		virtual uint64_t structureRevision() const = 0;
		virtual const _TyCapabilities& entries() const = 0;
		virtual const std::map<std::string, uint64_t>& providers() const = 0;
		virtual Result<ResolutionReport> probe(const ResolutionRequest& req) const = 0;
		virtual bool onChain(const DeviceId& device, const NodeId& ancestor) const = 0;
	};
	using _TyQuery = std::shared_ptr<const CapabilityQuery>;
}

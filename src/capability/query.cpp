#include <robotmind/capability/resolver.h>

namespace robotmind
{
	namespace
	{
		class SnapshotQuery final : public CapabilityQuery
		{
			ResolutionFrame m_frame;
			_TyCapabilities m_entries;

		public:
			explicit SnapshotQuery(ResolutionFrame&& frame) : m_frame(std::move(frame))
			{
				for (const auto& [key, entry] : m_frame.snapshot()->entries())
				{
					const CapabilityInstance& cap = entry.m_instance;
					m_entries.emplace(key, CapabilityView{ key, cap.getDefinition(), cap.getDeviceRefs(), cap.getLimits(), cap.getResourceClaims(), entry.m_assessment });
				}
			}

			bool ready() const override
			{
				return RegistryMode::Ready == m_frame.snapshot()->mode() && m_frame.context().m_body.has_value();
			}

			uint64_t now() const override
			{
				return m_frame.context().m_now;
			}

			uint64_t revision() const override
			{
				return m_frame.snapshot()->revision();
			}

			const RegistryScope& scope() const override
			{
				return m_frame.snapshot()->scope();
			}

			uint64_t structureRevision() const override
			{
				return m_frame.snapshot()->structureRevision();
			}

			const _TyCapabilities& entries() const override
			{
				return m_entries;
			}

			const std::map<std::string, uint64_t>& providers() const override
			{
				return m_frame.snapshot()->providers();
			}

			Result<ResolutionReport> probe(const ResolutionRequest& req) const override
			{
				return CapabilityResolver::probe(m_frame, req, {});
			}

			bool onChain(const DeviceId& device, const NodeId& ancestor) const override
			{
				if (!ready())
				{
					return false;
				}
				Result<std::vector<NodeId>> path = m_frame.context().m_body->getDevicePath(device);
				return path.ok() && container::with(path.value(), ancestor);
			}
		};
	}

	_TyQuery makeQuery(ResolutionFrame frame)
	{
		if (nullptr == frame.snapshot())
		{
			throw Error("SCOPE_CHANGED", "Missing capability snapshot");
		}
		return std::make_shared<SnapshotQuery>(std::move(frame));
	}
}

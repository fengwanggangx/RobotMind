#include <robotmind/provider/declared.h>

namespace robotmind
{
	namespace
	{
		class DeclaredProvider final : public IProvider
		{
			ProviderDescriptor m_descriptor;
			ProviderSnapshot m_snapshot;

		public:
			explicit DeclaredProvider(const ProviderDescriptor& info) : m_descriptor(info)
			{
			}

			const ProviderDescriptor& describe() const override
			{
				return m_descriptor;
			}

			ProviderSnapshot getSnapshot() const override
			{
				return m_snapshot;
			}

			Result<ProviderSnapshot> prepare(const ProviderSnapshot& context) override
			{
				if (ProviderPhase::Created != m_snapshot.m_phase || 0 == context.m_epoch || 0 == context.m_generation)
				{
					return Error("PROVIDER_NOT_READY", "Invalid preparation");
				}
				m_snapshot = context;
				m_snapshot.m_phase = ProviderPhase::Ready;
				++m_snapshot.m_revision;
				return m_snapshot;
			}

			Result<std::vector<ExportSpec>> describeOffers(const ProviderBinding& binding) const override
			{
				if (ProviderPhase::Ready != m_snapshot.m_phase || binding.m_id != m_snapshot.m_id)
				{
					return Error("PROVIDER_NOT_READY", "Not prepared");
				}
				std::vector<ExportSpec> out;
				for (const auto& item : m_descriptor.m_exports)
				{
					if (container::with(binding.m_exports, item.m_id))
					{
						out.push_back(item);
					}
				}
				return out;
			}

			void retire() override
			{
				if (ProviderPhase::Retired != m_snapshot.m_phase)
				{
					m_snapshot.m_phase = ProviderPhase::Retired;
					++m_snapshot.m_revision;
				}
			}
		};
	}

	std::unique_ptr<IProvider> declaredProvider(const ProviderDescriptor& info)
	{
		return std::make_unique<DeclaredProvider>(info);
	}
}

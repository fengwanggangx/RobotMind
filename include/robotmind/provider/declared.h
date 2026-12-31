#pragma once
#include <robotmind/provider/provider.h>

namespace robotmind
{
	// Lifecycle and static capability declarations only. Execution is bound separately.
	std::unique_ptr<IProvider> declaredProvider(const ProviderDescriptor& info);
}

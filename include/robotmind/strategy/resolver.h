#pragma once
#include <robotmind/ports/resolution.h>

namespace robotmind
{
	class ResolutionFrame;
}

namespace robotmind::strategy
{
	Result<CatalogSnapshot> compileCatalog(const std::string& skills, const std::string& strategies);
	Result<BindingProfile> parseProfile(const std::string& json, const ResolutionFrame& frame);
	Result<StepRequest> parseStep(const std::string& json);

	class StrategyResolver final : public ResolutionPort
	{
	public:
		Result<StrategyReport> probe(const StepRequest& req, const ResolutionContext& ctx) const override;
		Result<Decision> bind(const StepRequest& req, const ResolutionContext& ctx) const override;
		Result<RecheckReport> revalidate(const BoundStep& bound, const ResolutionContext& ctx) const override;
	};
}

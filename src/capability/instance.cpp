#include <limits>
#include <robotmind/capability/instance.h>

namespace robotmind
{
	const char* toString(Availability status)
	{
		switch (status)
		{
		case Availability::Stale:
			return "STALE";
		case Availability::Unavailable:
			return "UNAVAILABLE";
		case Availability::Restricted:
			return "RESTRICTED";
		case Availability::Busy:
			return "BUSY";
		case Availability::Available:
			return "AVAILABLE";
		default:
			return "UNKNOWN";
		}
	}

	CapabilityInstance::CapabilityInstance(const InstanceKey& key, uint64_t session, const Body& body, const std::string& version, const CapabilityDefinition& definition) : m_key(key), m_session(session), m_built_at(body.getState().m_revision), m_body_revision(body.getRevision()), m_implementation_version(version), m_definition(definition)
	{
	}

	Result<EffectiveLimit> CapabilityInstance::getLimit(const std::string& key) const
	{
		const auto mIter = m_limits.find(key);
		if (m_limits.end() == mIter)
		{
			return Error("LIMIT_UNKNOWN", "No such limit", key);
		}
		return mIter->second;
	}

	Result<Unit> CapabilityInstance::checkScope(const AssessmentContext& ctx) const
	{
		if (!ctx.m_body.has_value() || !ctx.m_body->isActive())
		{
			return Error("BODY_NOT_ACTIVE", "No active snapshot");
		}
		const Body& body = *ctx.m_body;
		if (m_session != ctx.m_session || body.getId() != m_key.m_body_id || body.getEpoch() != m_key.m_epoch || m_body_revision != body.getRevision())
		{
			return Error("BODY_STALE_EPOCH", "Obsolete body binding");
		}
		const auto mIter = ctx.m_providers.find(m_key.m_provider_id);
		if (ctx.m_providers.end() == mIter)
		{
			return Error("PROVIDER_RETIRED", "Implementation no longer present");
		}
		const ProviderSnapshot& provider = mIter->second;
		if (provider.m_id != m_key.m_provider_id || provider.m_body_id != body.getId() || provider.m_epoch != body.getEpoch() || provider.m_generation != m_key.m_generation)
		{
			return Error("PROVIDER_STALE_GENERATION", "Implementation replaced");
		}
		if (ProviderPhase::Retired == provider.m_phase)
		{
			return Error("PROVIDER_RETIRED", "Implementation retired");
		}
		return Unit{};
	}

	Result<Assessment> CapabilityInstance::assess(const AssessmentContext& ctx) const
	{
		Assessment result;
		result.m_key = m_key;
		result.m_evaluated_at = ctx.m_now;
		Result<Unit> scope = checkScope(ctx);
		if (!scope.ok())
		{
			result.m_status = Availability::Stale;
			result.m_reasons.push_back({ result.m_status, "scope", m_key.m_provider_id, scope.error().m_code, 0 });
			return result;
		}
		const Body& body = *ctx.m_body;
		result.m_body_revision = body.getState().m_revision;
		auto add = [&result](Availability status, const std::string& role, const std::string& id, const std::string& code, uint64_t revision)
		{
			result.m_reasons.push_back({ status, role, id, code, revision });
		};
		auto evidence = [&](const std::string& role, const std::string& id, uint64_t revision, std::optional<uint64_t> sample)
		{
			result.m_versions[role + "/" + id] = revision;
			if (!sample.has_value() || *sample > ctx.m_now || (ctx.m_max_age.has_value() && ctx.m_now - *sample >= *ctx.m_max_age))
			{
				add(Availability::Unknown, role, id, "EVIDENCE_EXPIRED", revision);
			}
			if (sample.has_value() && ctx.m_max_age.has_value() && *sample <= std::numeric_limits<uint64_t>::max() - *ctx.m_max_age)
			{
				uint64_t end = *sample + *ctx.m_max_age;
				result.m_valid_until = std::min(end, result.m_valid_until.value_or(end));
			}
		};
		const ProviderSnapshot& provider = ctx.m_providers.at(m_key.m_provider_id);
		evidence("provider", provider.m_id, provider.m_revision, provider.m_sample_time);
		if (ProviderPhase::Fault == provider.m_phase)
		{
			add(Availability::Unavailable, "provider", provider.m_id, "PROVIDER_FAULT", provider.m_revision);
		}
		else if (ProviderPhase::Ready != provider.m_phase)
		{
			add(Availability::Unknown, "provider", provider.m_id, "PROVIDER_NOT_READY", provider.m_revision);
		}
		for (const auto& [role, binding] : m_services)
		{
			const auto mIter = ctx.m_services.find(binding.first);
			if (ctx.m_services.end() == mIter)
			{
				add(Availability::Unknown, role, binding.first, "SERVICE_UNKNOWN", 0);
				continue;
			}
			const ServiceSnapshot& svc = mIter->second;
			if (binding.second != svc.m_contract)
			{
				add(Availability::Stale, role, binding.first, "SERVICE_REPLACED", svc.m_revision);
				continue;
			}
			evidence(role, binding.first, svc.m_revision, svc.m_sample_time);
			if (!svc.m_online.has_value())
			{
				add(Availability::Unknown, role, binding.first, "SERVICE_UNKNOWN", svc.m_revision);
			}
			else if (!*svc.m_online)
			{
				add(Availability::Unavailable, role, binding.first, "SERVICE_OFFLINE", svc.m_revision);
			}
		}
		for (const auto& [role, binding] : m_devices)
		{
			const DeviceId& id = binding.m_ref.m_device_id;
			Result<Device> device = body.getDevice(id);
			if (!device.ok())
			{
				return device.error();
			}
			const DeviceState& state = device.value().getState();
			uint64_t rev = state.m_revision;
			evidence(role, id.m_value, rev, state.m_last_update);
			if (state.m_disconnected || DeviceLifecycle::Offline == state.m_lifecycle || DeviceLifecycle::Disabled == state.m_lifecycle || DeviceLifecycle::ShuttingDown == state.m_lifecycle || Health::Fault == state.m_health)
			{
				add(Availability::Unavailable, role, id.m_value, "DEVICE_FAULT", rev);
			}
			else if (DeviceLifecycle::Ready != state.m_lifecycle || Health::Unknown == state.m_health || Activity::Unknown == state.m_activity)
			{
				add(Availability::Unknown, role, id.m_value, "DEVICE_STATE_UNKNOWN", rev);
			}
			if (Health::Warning == state.m_health || Health::Degraded == state.m_health)
			{
				add(Availability::Restricted, role, id.m_value, "DEVICE_RESTRICTED", rev);
			}
			if (Activity::Busy == state.m_activity || Activity::Stopping == state.m_activity)
			{
				add(Availability::Busy, role, id.m_value, "DEVICE_BUSY", rev);
			}
		}
		for (const auto& [key, limit] : m_limits)
		{
			if (!limit.m_known)
			{
				add(Availability::Unknown, "limit", key, "LIMIT_UNKNOWN", m_built_at);
			}
		}
		std::ranges::sort(result.m_reasons);
		if (!result.m_reasons.empty())
		{
			result.m_status = result.m_reasons.front().m_status;
		}
		return result;
	}

	Result<RequestAssessment> CapabilityInstance::evaluateRequest(const AssessmentContext& ctx, const DefinitionKey& requirement, const std::vector<Argument>& args) const
	{
		Result<Assessment> assessment = assess(ctx);
		if (!assessment.ok())
		{
			return assessment.error();
		}
		RequestAssessment result;
		result.m_availability = std::move(assessment).value();
		if (Availability::Stale == result.m_availability.m_status)
		{
			return result;
		}
		result.m_contract_match = m_definition.matches(requirement);
		if (!result.m_contract_match)
		{
			result.m_errors.emplace_back("CAPABILITY_VERSION_MISMATCH", "Incompatible request", requirement.m_name);
			return result;
		}
		Result<_TyValues> values = m_definition.validateInput(args);
		if (!values.ok())
		{
			result.m_errors.push_back(values.error());
			return result;
		}
		for (const auto& param : m_definition.getInputs())
		{
			if (FieldType::Frame != param.m_type && FieldType::Pose != param.m_type)
			{
				continue;
			}
			const auto mIter = values.value().find(param.m_name);
			if (values.value().end() == mIter)
			{
				continue;
			}
			const _TyValues& fields = std::get<_TyValues>(mIter->second.m_value);
			uint64_t sample = static_cast<uint64_t>(std::get<int64_t>(fields.at("sample_time_ms").m_value));
			if (sample > ctx.m_now || (ctx.m_max_age.has_value() && ctx.m_now - sample >= *ctx.m_max_age))
			{
				result.m_errors.emplace_back("EVIDENCE_EXPIRED", "Stale request input", param.m_name);
			}
			if (FieldType::Frame == param.m_type && (m_key.m_body_id.m_value != std::get<std::string>(fields.at("body_id").m_value) || m_key.m_epoch != static_cast<uint64_t>(std::get<int64_t>(fields.at("epoch").m_value))))
			{
				result.m_errors.emplace_back("BODY_STALE_EPOCH", "Frame belongs to another activation", param.m_name);
			}
		}
		result.m_input_valid = result.m_errors.empty();
		result.m_limits_checked = true;
		result.m_limit_match = true;
		for (const auto& [key, limit] : m_limits)
		{
			if (!limit.m_known)
			{
				result.m_limit_match = false;
				continue;
			}
			const std::string& field = limit.m_spec.m_parameter;
			if (field.empty() || !container::with(values.value(), field))
			{
				continue;
			}
			const Range& range = limit.m_range;
			const PropertyValue& input = values.value().at(field);
			if (LimitKind::Interval != limit.m_spec.m_kind)
			{
				bool allowed = LimitKind::Choices == limit.m_spec.m_kind ? container::with(range.m_choices, std::get<std::string>(input.m_value)) : !std::get<bool>(input.m_value) || range.m_allowed.value_or(false);
				if (!allowed)
				{
					result.m_limit_match = false;
					result.m_errors.emplace_back("OUT_OF_RANGE", "Unsupported choice or permission", field, key);
				}
				continue;
			}
			double value = std::get<double>(input.m_value);
			bool below = range.below(value);
			bool above = range.above(value);
			if (below || above)
			{
				result.m_limit_match = false;
				result.m_errors.emplace_back("OUT_OF_RANGE", "Outside effective range", field, key, std::to_string(value) + " " + range.m_unit + " bound=" + std::to_string(below ? *range.m_min : *range.m_max));
			}
		}
		result.m_eligible = result.m_input_valid && result.m_limit_match && Availability::Available == result.m_availability.m_status;
		return result;
	}
}

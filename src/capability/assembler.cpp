#include <atomic>
#include <random>
#include <robotmind/capability/assembler.h>
#include <tuple>

namespace robotmind
{
	namespace
	{
		uint64_t newSession()
		{
			// A fresh per-process starting point, followed by unique local IDs.
			static std::atomic<uint64_t> next{ []()
			{
				std::random_device source;
				return std::uniform_int_distribution<uint64_t>(1, INT64_MAX)(source);
			}() };
			return next.fetch_add(1, std::memory_order_relaxed);
		}

		void retireAll(std::map<std::string, std::unique_ptr<IProvider>>& providers)
		{
			for (auto& [id, provider] : providers)
			{
				provider->retire();
			}
		}

		void mergeReport(ValidationReport& destination, const ValidationReport& source)
		{
			destination.m_errors.insert(destination.m_errors.end(), source.m_errors.begin(), source.m_errors.end());
			destination.m_warnings.insert(destination.m_warnings.end(), source.m_warnings.begin(), source.m_warnings.end());
		}

		const CapabilityDefinition* lookup(const AssemblyInput& input, const DefinitionKey& key)
		{
			const auto vIter = std::ranges::find(input.m_definitions, key, &CapabilityDefinition::getKey);
			return input.m_definitions.end() == vIter ? nullptr : &*vIter;
		}
	}

	CapabilityAssembler::CapabilityAssembler(const BodyManager& manager) : m_manager(manager), m_session(newSession())
	{
	}

	CapabilityAssembler::~CapabilityAssembler()
	{
		retireAll(m_providers);
	}

	void CapabilityAssembler::clearProviders()
	{
		retireAll(m_providers);
		m_providers.clear();
	}

	Result<Unit> CapabilityAssembler::withdrawProvider(const std::string& id, uint64_t generation)
	{
		const auto mIter = m_providers.find(id);
		if (m_providers.end() == mIter || generation != mIter->second->getSnapshot().m_generation)
		{
			return Error("PROVIDER_STALE_GENERATION", "Provider no longer active", id);
		}
		mIter->second->retire();
		m_providers.erase(mIter);
		return Unit{};
	}

	ValidationReport CapabilityAssembler::validatePlan(const AssemblyInput& input, const ProviderPlan& plan, const Body& body) const
	{
		ValidationReport report;
		std::map<DefinitionKey, size_t> keys;
		size_t index = 0;
		for (const auto& def : input.m_definitions)
		{
			mergeReport(report, def.validateDefinition());
			const auto [entry, inserted] = keys.emplace(def.getKey(), index);
			if (!inserted)
			{
				report.m_errors.emplace_back("CAPABILITY_DUPLICATE_KEY", "Duplicate indices " + std::to_string(entry->second) + " and " + std::to_string(index), def.getKey().m_name);
			}
			++index;
		}
		if (plan.m_body_id != body.getId() || plan.m_revision != body.getRevision())
		{
			report.m_errors.emplace_back("BINDING_BODY_MISMATCH", "Wrong body or revision");
		}
		std::set<std::string> ids;
		for (const auto& binding : plan.m_bindings)
		{
			const std::string& id = binding.m_id;
			if (id.empty() || !ids.insert(id).second)
			{
				report.m_errors.emplace_back("PROVIDER_DUPLICATE_ID", "Invalid provider id", id);
			}
			const auto mIter = input.m_types.find(binding.m_type);
			if (input.m_types.end() == mIter || !input.m_factory || mIter->second.m_type != binding.m_type)
			{
				report.m_errors.emplace_back("PROVIDER_UNKNOWN_TYPE", "No provider type", id, binding.m_type);
				continue;
			}
			const ProviderDescriptor& desc = mIter->second;
			std::unique_ptr<IProvider> provider = input.m_factory(desc);
			if (nullptr == provider || provider->describe() != desc)
			{
				report.m_errors.emplace_back("PROVIDER_UNKNOWN_TYPE", "Factory rejected provider", id);
				continue;
			}
			mergeReport(report, provider->validateBinding(binding, body, input.m_services));
			std::set<std::string> declared, enabled, limits;
			for (const auto& item : desc.m_exports)
			{
				if (item.m_id.empty() || !declared.insert(item.m_id).second)
				{
					report.m_errors.emplace_back("PROVIDER_DUPLICATE_EXPORT", "Duplicate export", id, item.m_id);
				}
			}
			for (const auto& name : binding.m_exports)
			{
				const auto vIter = std::ranges::find(desc.m_exports, name, &ExportSpec::m_id);
				if (desc.m_exports.end() == vIter || !enabled.insert(name).second)
				{
					report.m_errors.emplace_back("PROVIDER_EXPORT_UNKNOWN", "Unknown or repeated export", id, name);
					continue;
				}
				const ExportSpec& item = *vIter;
				const CapabilityDefinition* def = lookup(input, item.m_definition);
				if (nullptr == def)
				{
					report.m_errors.emplace_back("CAPABILITY_VERSION_MISMATCH", "Exact definition unavailable", id, name);
					continue;
				}
				for (const auto& role : item.m_roles)
				{
					if (!container::with(binding.m_devices, role) && !container::with(binding.m_services, role))
					{
						report.m_errors.emplace_back("BINDING_ROLE_MISSING", "Missing export role", id, role);
					}
				}
				for (const auto& [role, mode] : def->getResourceRoles())
				{
					const auto resource = item.m_resources.find(role);
					if (item.m_resources.end() == resource || resource->second < mode)
					{
						report.m_errors.emplace_back("BINDING_RESOURCE_MISSING", "Insufficient access mode", id, role);
					}
				}
				for (const auto& [role, mode] : item.m_resources)
				{
					if ("workspace" != role && !container::with(item.m_roles, role))
					{
						report.m_errors.emplace_back("BINDING_RESOURCE_MISSING", "Resource outside role set", id, role);
					}
				}
				for (const auto& role : item.m_roles)
				{
					if (!container::with(item.m_resources, role))
					{
						report.m_errors.emplace_back("BINDING_RESOURCE_MISSING", "Role needs a resource", id, role);
					}
				}
				for (const auto& spec : def->getLimits())
				{
					limits.insert(spec.m_key);
					const auto source = item.m_limits.find(spec.m_key);
					if (item.m_limits.end() == source || !container::with(item.m_roles, source->second.m_role) || !container::with(binding.m_devices, source->second.m_role))
					{
						report.m_errors.emplace_back("BINDING_ROLE_MISSING", "Missing limit source", id, spec.m_key);
					}
				}
			}
			for (const auto& [key, range] : binding.m_limits)
			{
				if (!container::with(limits, key))
				{
					report.m_errors.emplace_back("LIMIT_UNKNOWN", "Unknown configured dimension", id, key);
				}
			}
		}
		return report;
	}

	Result<CapabilityInstance> CapabilityAssembler::bind(const Body& body, uint64_t session, const ProviderSnapshot& snapshot, const ProviderBinding& binding, const ProviderDescriptor& descriptor, const ExportSpec& offer, const CapabilityDefinition& definition, const _TyServices& services)
	{
		InstanceKey key{ body.getId(), body.getEpoch(), binding.m_id, snapshot.m_generation, offer.m_id };
		CapabilityInstance instance(key, session, body, descriptor.m_version, definition);
		for (const auto& role : offer.m_roles)
		{
			const auto mIter = binding.m_devices.find(role);
			if (binding.m_devices.end() != mIter)
			{
				const DeviceId& id = mIter->second;
				instance.m_devices.emplace(role, BoundDevice{ { key.m_body_id, key.m_epoch, id }, body.getDeviceNode(id).value().m_id });
			}
			else
			{
				const std::string& service = binding.m_services.at(role);
				instance.m_services.emplace(role, std::make_pair(service, services.at(service).m_contract));
			}
		}
		for (const auto& [role, access] : offer.m_resources)
		{
			std::string resource = "workspace/main";
			if (container::with(instance.m_devices, role))
			{
				resource = "device/" + instance.m_devices.at(role).m_ref.m_device_id.m_value;
			}
			else if (container::with(instance.m_services, role))
			{
				resource = "service/" + instance.m_services.at(role).first;
			}
			std::string scoped = key.m_body_id.m_value + "/" + std::to_string(key.m_epoch) + "/" + resource;
			Access& mode = instance.m_resources[scoped];
			mode = std::max(mode, access);
		}
		for (const auto& spec : definition.getLimits())
		{
			const LimitSource& source = offer.m_limits.at(spec.m_key);
			Device device = body.getDevice(binding.m_devices.at(source.m_role)).value();
			EffectiveLimit& limit = instance.m_limits[spec.m_key];
			limit.m_spec = spec;
			limit.m_range.m_unit = spec.m_unit;
			Range physical;
			physical.m_unit = spec.m_unit;
			limit.m_known = !source.m_min_field.empty() || !source.m_max_field.empty();
			if (LimitKind::Interval != spec.m_kind)
			{
				if (limit.m_known)
				{
					return Error("DEVICE_INVALID_LIMIT", "Unexpected numeric source", spec.m_key);
				}
				const PropertySet& values = device.getLimits();
				limit.m_known = !source.m_value_field.empty() && values.has(source.m_value_field);
				if (limit.m_known && LimitKind::Choices == spec.m_kind)
				{
					Result<PropertyValue::_TyArray> choices = values.getAs<PropertyValue::_TyArray>(source.m_value_field);
					if (!choices.ok())
					{
						return choices.error();
					}
					for (const auto& item : choices.value())
					{
						const std::string* name = std::get_if<std::string>(&item.m_value);
						if (nullptr == name || name->empty())
						{
							return Error("DEVICE_INVALID_LIMIT", "Invalid choice", spec.m_key);
						}
						physical.m_choices.insert(*name);
					}
				}
				if (limit.m_known && LimitKind::Permission == spec.m_kind)
				{
					Result<bool> allowed = values.getAs<bool>(source.m_value_field);
					if (!allowed.ok())
					{
						return allowed.error();
					}
					physical.m_allowed = allowed.value();
				}
			}
			for (const std::string& field : { source.m_min_field, source.m_max_field })
			{
				if (field.empty())
				{
					continue;
				}
				if (!device.getLimits().has(field))
				{
					limit.m_known = false;
					continue;
				}
				Result<double> number = device.getLimits().getAs<double>(field);
				if (!number.ok() || !std::isfinite(number.value()))
				{
					return Error("DEVICE_INVALID_LIMIT", "Invalid device bound", field);
				}
				(field == source.m_min_field ? physical.m_min : physical.m_max) = number.value();
			}
			limit.m_sources.push_back({ device.getId().m_value, !source.m_value_field.empty() ? source.m_value_field : source.m_min_field.empty() ? source.m_max_field
			                                                                                                                                      : source.m_min_field + ".." + source.m_max_field,
			    device.getState().m_revision, physical });
			if (source.m_supported.has_value())
			{
				limit.m_sources.push_back({ descriptor.m_type, spec.m_key, snapshot.m_generation, *source.m_supported });
			}
			const auto configured = binding.m_limits.find(spec.m_key);
			if (binding.m_limits.end() != configured)
			{
				limit.m_sources.push_back({ binding.m_id, spec.m_key, snapshot.m_generation, configured->second });
			}
			Range& range = limit.m_range;
			for (const auto& evidence : limit.m_sources)
			{
				const Range& r = evidence.m_range;
				if (r.m_unit != spec.m_unit)
				{
					return Error("LIMIT_UNIT_MISMATCH", "Incompatible units", spec.m_key, evidence.m_source);
				}
				if (!limit.m_known && &evidence == &limit.m_sources.front() && LimitKind::Interval != spec.m_kind)
				{
					continue;
				}
				if (LimitKind::Interval != spec.m_kind && (r.m_min.has_value() || r.m_max.has_value()))
				{
					return Error("DEVICE_INVALID_LIMIT", "Unexpected interval", spec.m_key);
				}
				if (LimitKind::Permission == spec.m_kind)
				{
					if (!r.m_allowed.has_value() || !r.m_choices.empty())
					{
						return Error("DEVICE_INVALID_LIMIT", "Expected permission", spec.m_key);
					}
					range.m_allowed = range.m_allowed.value_or(true) && *r.m_allowed;
					continue;
				}
				if (LimitKind::Choices == spec.m_kind)
				{
					if (r.m_allowed.has_value() || r.m_choices.empty())
					{
						return Error("DEVICE_INVALID_LIMIT", "Expected choices", spec.m_key);
					}
					if (range.m_choices.empty())
					{
						range.m_choices = r.m_choices;
					}
					else
					{
						std::erase_if(range.m_choices, [&r](const std::string& value)
						{
							return !container::with(r.m_choices, value);
						});
						if (range.m_choices.empty())
						{
							return Error("LIMIT_EMPTY_INTERSECTION", "No supported choices", spec.m_key);
						}
					}
					continue;
				}
				if (!r.m_choices.empty() || r.m_allowed.has_value())
				{
					return Error("DEVICE_INVALID_LIMIT", "Expected interval", spec.m_key);
				}
				if (!std::isfinite(r.m_min.value_or(0)) || !std::isfinite(r.m_max.value_or(0)))
				{
					return Error("DEVICE_INVALID_LIMIT", "Non-finite bound", spec.m_key);
				}
				if (r.m_min.has_value() && (!range.m_min.has_value() || *r.m_min > *range.m_min))
				{
					range.m_min = r.m_min;
					range.m_include_min = r.m_include_min;
				}
				else if (r.m_min == range.m_min)
				{
					range.m_include_min = range.m_include_min && r.m_include_min;
				}
				if (r.m_max.has_value() && (!range.m_max.has_value() || *r.m_max < *range.m_max))
				{
					range.m_max = r.m_max;
					range.m_include_max = r.m_include_max;
				}
				else if (r.m_max == range.m_max)
				{
					range.m_include_max = range.m_include_max && r.m_include_max;
				}
			}
			if (range.m_min.has_value() && range.m_max.has_value() && (*range.m_min > *range.m_max || (*range.m_min == *range.m_max && (!range.m_include_min || !range.m_include_max))))
			{
				return Error("LIMIT_EMPTY_INTERSECTION", "No feasible value", spec.m_key);
			}
		}
		return instance;
	}

	AssemblyReport CapabilityAssembler::assemble(const AssemblyInput& input, const ProviderPlan& plan, uint64_t now)
	{
		return build(input, plan, now, false);
	}

	AssemblyReport CapabilityAssembler::replaceProvider(const AssemblyInput& input, const ProviderPlan& single, uint64_t now)
	{
		return build(input, single, now, true);
	}

	AssemblyReport CapabilityAssembler::build(const AssemblyInput& input, const ProviderPlan& plan, uint64_t now, bool replaceOne)
	{
		AssemblyReport report;
		Result<Body> active = m_manager.getActiveSnapshot();
		if (!active.ok())
		{
			report.m_validation.m_errors.push_back(active.error());
			return report;
		}
		const Body& body = active.value();
		if (replaceOne)
		{
			if (1 != plan.m_bindings.size() || !container::with(m_providers, plan.m_bindings.front().m_id) || body.getEpoch() != m_providers.at(plan.m_bindings.front().m_id)->getSnapshot().m_epoch)
			{
				report.m_validation.m_errors.emplace_back("PROVIDER_STALE_GENERATION", "Expected one existing provider in this epoch");
				return report;
			}
		}
		report.m_validation = validatePlan(input, plan, body);
		if (!report.m_validation.valid())
		{
			return report;
		}
		std::map<std::string, std::unique_ptr<IProvider>> candidates;
		std::vector<CapabilityInstance> instances;
		for (const auto& binding : plan.m_bindings)
		{
			const ProviderDescriptor& desc = input.m_types.at(binding.m_type);
			std::unique_ptr<IProvider>& provider = candidates[binding.m_id];
			provider = input.m_factory(desc);
			if (nullptr == provider)
			{
				candidates.erase(binding.m_id);
				report.m_validation.m_errors.emplace_back("PROVIDER_UNKNOWN_TYPE", "Missing implementation", binding.m_id);
				break;
			}
			if (provider->describe() != desc)
			{
				report.m_validation.m_errors.emplace_back("PROVIDER_UNKNOWN_TYPE", "Factory descriptor mismatch", binding.m_id);
				break;
			}
			ProviderSnapshot initial{ binding.m_id, body.getId(), body.getEpoch(), ++m_next_generation, 0, now, ProviderPhase::Preparing, {} };
			Result<ProviderSnapshot> ready = provider->prepare(initial);
			if (!ready.ok())
			{
				report.m_validation.m_errors.push_back(ready.error());
				break;
			}
			ProviderSnapshot actual = provider->getSnapshot();
			if (initial.m_id != actual.m_id || initial.m_body_id != actual.m_body_id || initial.m_epoch != actual.m_epoch || initial.m_generation != actual.m_generation || ProviderPhase::Ready != actual.m_phase)
			{
				report.m_validation.m_errors.emplace_back("PROVIDER_NOT_READY", "Inconsistent preparation", binding.m_id);
				break;
			}
			Result<std::vector<ExportSpec>> offers = provider->describeOffers(binding);
			if (!offers.ok())
			{
				report.m_validation.m_errors.push_back(offers.error());
				break;
			}
			std::set<std::string> pending(binding.m_exports.begin(), binding.m_exports.end());
			for (const auto& offer : offers.value())
			{
				const auto vIter = std::ranges::find(desc.m_exports, offer.m_id, &ExportSpec::m_id);
				if (desc.m_exports.end() == vIter || 0 == pending.erase(offer.m_id) || vIter->m_definition != offer.m_definition || vIter->m_resources != offer.m_resources || vIter->m_roles != offer.m_roles || vIter->m_limits != offer.m_limits)
				{
					report.m_validation.m_errors.emplace_back("PROVIDER_EXPORT_UNKNOWN", "Undeclared or altered offer", binding.m_id, offer.m_id);
					break;
				}
				Result<CapabilityInstance> built = bind(body, m_session, actual, binding, desc, offer, *lookup(input, offer.m_definition), input.m_services);
				if (!built.ok())
				{
					report.m_validation.m_errors.push_back(built.error());
					break;
				}
				instances.push_back(std::move(built).value());
			}
			if (!pending.empty())
			{
				report.m_validation.m_errors.emplace_back("PROVIDER_EXPORT_UNKNOWN", "Missing offer", binding.m_id, *pending.begin());
			}
			if (!report.m_validation.valid())
			{
				break;
			}
		}
		// A later preparation callback may invalidate an earlier candidate.
		for (const auto& instance : instances)
		{
			const InstanceKey& key = instance.getKey();
			ProviderSnapshot latest = candidates.at(key.m_provider_id)->getSnapshot();
			if (latest.m_id != key.m_provider_id || latest.m_body_id != key.m_body_id || latest.m_epoch != key.m_epoch || latest.m_generation != key.m_generation || ProviderPhase::Ready != latest.m_phase)
			{
				report.m_validation.m_errors.emplace_back("PROVIDER_STALE_GENERATION", "Changed during preparation", key.m_provider_id);
				break;
			}
		}
		Result<Body> current = m_manager.getActiveSnapshot();
		if (!current.ok() || body.getEpoch() != current.value().getEpoch() || body.getId() != current.value().getId())
		{
			report.m_validation.m_errors.emplace_back("BODY_STALE_EPOCH", "Body changed during assembly");
		}
		if (!report.m_validation.valid())
		{
			retireAll(candidates);
			return report;
		}
		std::ranges::sort(instances, [](const CapabilityInstance& a, const CapabilityInstance& b)
		{
			const InstanceKey& left = a.getKey();
			const InstanceKey& right = b.getKey();
			return std::tie(a.getDefinitionKey(), left.m_provider_id, left.m_export_id) < std::tie(b.getDefinitionKey(), right.m_provider_id, right.m_export_id);
		});
		if (replaceOne)
		{
			auto& [id, provider] = *candidates.begin();
			m_providers.at(id).swap(provider);
		}
		else
		{
			m_providers.swap(candidates);
		}
		retireAll(candidates);
		report.m_instances = std::move(instances);
		return report;
	}

	AssessmentContext CapabilityAssembler::context(const _TyServices& services, uint64_t now, std::optional<uint64_t> maxAge) const
	{
		AssessmentContext ctx;
		ctx.m_session = m_session;
		ctx.m_now = now;
		ctx.m_max_age = maxAge;
		ctx.m_services = services;
		Result<Body> body = m_manager.getActiveSnapshot();
		if (body.ok())
		{
			ctx.m_body = std::move(body).value();
		}
		for (const auto& [id, provider] : m_providers)
		{
			ctx.m_providers.emplace(id, provider->getSnapshot());
		}
		return ctx;
	}

	Result<std::vector<CapabilityInstance>> AssemblyReport::find(const DefinitionKey& minimum) const
	{
		if (!m_validation.valid())
		{
			return m_validation.m_errors.front();
		}
		std::vector<CapabilityInstance> result;
		for (const auto& instance : m_instances)
		{
			if (instance.getDefinition().matches(minimum))
			{
				result.push_back(instance);
			}
		}
		if (result.empty())
		{
			return Error("NO_CAPABILITY", "No matching export", minimum.m_name);
		}
		return result;
	}
}

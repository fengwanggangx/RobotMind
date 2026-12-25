#include <robotmind/capability/runtime.h>

namespace robotmind
{
	namespace
	{
		UpdateReceipt accepted(UpdateReceipt receipt)
		{
			receipt.m_source_accepted = true;
			return receipt;
		}
	}

	Subscription CapabilityRuntime::subscribe(const ChangeFilter& filter, _TyObserver&& observer)
	{
		return m_publisher.subscribe(snapshot(), filter, std::move(observer));
	}

	Result<UpdateReceipt> CapabilityRuntime::dispatch(uint64_t now, _TyAction&& action)
	{
		if (RegistryMode::Closed == snapshot()->mode())
		{
			return Error("REGISTRY_CLOSED", "Runtime closed");
		}
		if (now < m_now)
		{
			return Error("CLOCK_REGRESSION", "Clock cannot move backwards");
		}
		if (m_writing)
		{
			m_queue.emplace_back([this, now, fn = std::move(action)]() mutable
			{
				return perform(now, std::move(fn));
			});
			UpdateReceipt receipt;
			receipt.m_before = receipt.m_after = snapshot()->revision();
			receipt.m_mode = snapshot()->mode();
			receipt.m_deferred = true;
			return receipt;
		}
		// Only drain the previous round. A callback cannot recursively run another writer.
		std::deque<_TyAction> pending;
		pending.swap(m_queue);
		for (auto& fn : pending)
		{

			Result<UpdateReceipt> result = fn();
			if (!result.ok())
			{
				m_deferred_errors.push_back(result.error());
			}
			else
			{
				for (const auto& error : result.value().m_diagnostics)
				{
					m_deferred_errors.push_back(error);
				}
			}
		}
		return perform(now, std::move(action));
	}

	Result<UpdateReceipt> CapabilityRuntime::perform(uint64_t now, _TyAction&& action)
	{
		if (RegistryMode::Closed == snapshot()->mode())
		{
			return Error("REGISTRY_CLOSED", "Runtime closed");
		}
		if (now < m_now)
		{
			return Error("CLOCK_REGRESSION", "Deferred update advanced clock");
		}
		m_now = now;
		m_writing = true;

		struct Guard
		{
			bool& m_flag;

			~Guard()
			{
				m_flag = false;
			}
		} guard{ m_writing };

		_TySnapshot before = snapshot();
		Result<UpdateReceipt> result = action();
		_TySnapshot after = snapshot();
		if (before->revision() != after->revision())
		{
			size_t failed = m_publisher.publish(before, after);
			if (0 != failed && result.ok())
			{
				UpdateReceipt receipt = std::move(result).value();
				receipt.m_diagnostics.emplace_back("RESYNC_REQUIRED", "Observer delivery failed", "", std::to_string(failed));
				return receipt;
			}
		}
		return result;
	}

	UpdateReceipt CapabilityRuntime::refresh(bool sourceAccepted, bool force, AssessmentContext* captured)
	{
		AssessmentContext ctx = context();
		if (snapshot()->scope() != scopeOf(ctx))
		{
			m_assembler.clearProviders();
			m_services.clear();
			m_input.reset();
			m_plan = ProviderPlan{};
		}
		UpdateReceipt receipt = m_registry.synchronize(ctx, nullptr, "", force);
		if (nullptr != captured)
		{
			*captured = std::move(ctx);
		}
		receipt.m_source_accepted = sourceAccepted;
		return receipt;
	}

	Result<UpdateReceipt> CapabilityRuntime::tick(uint64_t now)
	{
		return dispatch(now, [this]()
		{
			return refresh();
		});
	}

	Result<UpdateReceipt> CapabilityRuntime::setMaxAge(std::optional<uint64_t> age, uint64_t now)
	{
		if (0 == age)
		{
			return Error("INVALID_MAX_AGE", "Age must be positive or absent");
		}
		return dispatch(now, [this, age]()
		{
			m_max_age = age;
			return refresh(true);
		});
	}

	Result<UpdateReceipt> CapabilityRuntime::applyDeviceUpdate(const StateUpdate& update, uint64_t now)
	{
		return dispatch(now, [this, update]() -> Result<UpdateReceipt>
		{
			Result<Unit> applied = m_manager.applyStateUpdate(update);
			if (!applied.ok())
			{
				return applied.error();
			}
			return refresh(true);
		});
	}

	Result<UpdateReceipt> CapabilityRuntime::submitServiceState(const RegistryScope& scope, const std::string& id, const ServiceSnapshot& state, uint64_t now)
	{
		return dispatch(now, [this, scope, id, state]() -> Result<UpdateReceipt>
		{
			if (snapshot()->scope() != scope || scopeOf(context()) != scope)
			{
				return Error("BODY_STALE_EPOCH", "Service scope changed", id);
			}
			const auto old = m_services.find(id);
			if (m_services.end() == old)
			{
				return Error("BINDING_SERVICE_MISSING", "Unknown service", id);
			}
			const ServiceSnapshot& previous = old->second;
			if (state.m_revision < previous.m_revision || state.m_sample_time < previous.m_sample_time)
			{
				return Error("SERVICE_STALE_UPDATE", "Old service snapshot", id);
			}
			if (state.m_revision == previous.m_revision)
			{
				if (state.m_contract != previous.m_contract || state.m_online != previous.m_online || state.m_sample_time != previous.m_sample_time)
				{
					old->second.m_online.reset();
					return m_registry.reset(RegistryMode::Invalid, scope, m_now, Error("SOURCE_VERSION_CONFLICT", "Ambiguous service revision", id));
				}
				return refresh();
			}
			if (previous.m_contract != state.m_contract)
			{
				for (const auto& key : snapshot()->index().dependents(SourceKey::service(id)))
				{
					if (Availability::Stale == snapshot()->entries().at(key).m_assessment.m_status)
					{
						return Error("SERVICE_STALE_UPDATE", "Reassemble before changing a stale service contract", id);
					}
				}
			}
			old->second = state;
			return refresh(true);
		});
	}

	Result<UpdateReceipt> CapabilityRuntime::install(const AssemblyInput& input, const ProviderPlan& plan, bool activate)
	{
		Result<Body> target = m_manager.getBody(plan.m_body_id);
		if (!target.ok())
		{
			return target.error();
		}
		ValidationReport validation = m_assembler.validatePlan(input, plan, target.value());
		if (!validation.valid())
		{
			return validation.m_errors.front();
		}
		if (activate)
		{
			Result<Body> switched = m_manager.switchBody(plan.m_body_id);
			if (!switched.ok())
			{
				return switched.error();
			}
		}
		else if (!target.value().isActive())
		{
			return Error("BODY_NOT_ACTIVE", "Reload requires active body");
		}
		bool changed = target.value().getId() != snapshot()->scope().m_body_id || m_manager.getActiveSnapshot().value().getEpoch() != snapshot()->scope().m_epoch;
		AssemblyReport report = m_assembler.assemble(input, plan, m_now);
		if (!report.m_validation.valid())
		{
			if (!changed)
			{
				return report.m_validation.m_errors.front();
			}
			m_assembler.clearProviders();
			m_services.clear();
			m_input = input;
			m_plan = plan;
			return accepted(m_registry.reset(RegistryMode::Pending, scopeOf(context()), m_now, report.m_validation.m_errors.front()));
		}
		m_input = input;
		m_plan = plan;
		m_services = input.m_services;
		return accepted(m_registry.synchronize(context(), &report, ""));
	}

	Result<UpdateReceipt> CapabilityRuntime::activateAndAssemble(const AssemblyInput& input, const ProviderPlan& plan, uint64_t now)
	{
		return dispatch(now, [this, input, plan]()
		{
			return install(input, plan, true);
		});
	}

	Result<UpdateReceipt> CapabilityRuntime::reload(const AssemblyInput& input, const ProviderPlan& plan, uint64_t now)
	{
		return dispatch(now, [this, input, plan]()
		{
			return install(input, plan, false);
		});
	}

	Result<Unit> CapabilityRuntime::checkProvider(const ProviderRef& ref) const
	{
		_TySnapshot current = snapshot();
		if (RegistryMode::Ready != current->mode() || !m_input.has_value())
		{
			return Error("REGISTRY_INVALID", "Assembly required");
		}
		if (ref.m_scope != current->scope() || ref.m_scope != scopeOf(context()))
		{
			return Error("BODY_STALE_EPOCH", "Wrong body");
		}
		const auto mIter = current->providers().find(ref.m_id);
		if (current->providers().end() == mIter || mIter->second != ref.m_generation)
		{
			return Error("PROVIDER_STALE_GENERATION", "Obsolete provider", ref.m_id);
		}
		if (ref.m_structure_revision != current->structureRevision())
		{
			return Error("REGISTRY_REVISION_CONFLICT", "Outdated structure", ref.m_id);
		}
		return Unit{};
	}

	Result<UpdateReceipt> CapabilityRuntime::replaceProvider(const ProviderRef& ref, const AssemblyInput& input, const ProviderPlan& single, uint64_t now)
	{
		return dispatch(now, [this, ref, input, single]() -> Result<UpdateReceipt>
		{
			Result<Unit> valid = checkProvider(ref);
			if (!valid.ok())
			{
				return valid.error();
			}
			if (1 != single.m_bindings.size() || ref.m_id != single.m_bindings.front().m_id)
			{
				return Error("REGISTRY_SCOPE_MISMATCH", "Expected exactly the selected provider");
			}
			AssemblyInput candidate = input;
			candidate.m_services = m_services;
			AssemblyReport report = m_assembler.replaceProvider(candidate, single, m_now);
			if (!report.m_validation.valid())
			{
				return report.m_validation.m_errors.front();
			}
			for (auto& binding : m_plan.m_bindings)
			{
				if (ref.m_id == binding.m_id)
				{
					binding = single.m_bindings.front();
				}
			}
			m_input = std::move(candidate);
			return accepted(m_registry.synchronize(context(), &report, ref.m_id));
		});
	}

	Result<UpdateReceipt> CapabilityRuntime::withdrawProvider(const ProviderRef& ref, uint64_t now)
	{
		return dispatch(now, [this, ref]() -> Result<UpdateReceipt>
		{
			Result<Unit> valid = checkProvider(ref);
			if (!valid.ok())
			{
				return valid.error();
			}
			Result<Unit> retired = m_assembler.withdrawProvider(ref.m_id, ref.m_generation);
			if (!retired.ok())
			{
				return retired.error();
			}
			container::remove_at(m_plan.m_bindings, [&ref](const ProviderBinding& binding)
			{
				return ref.m_id == binding.m_id;
			});
			AssemblyReport empty;
			return accepted(m_registry.synchronize(context(), &empty, ref.m_id));
		});
	}

	Result<UpdateReceipt> CapabilityRuntime::recover(uint64_t now)
	{
		return dispatch(now, [this]() -> Result<UpdateReceipt>
		{
			if (RegistryMode::Ready == snapshot()->mode())
			{
				return refresh(false, true);
			}
			if (!m_input.has_value())
			{
				return Error("REGISTRY_PENDING", "Full assembly required");
			}
			AssemblyInput retry = *m_input;
			if (RegistryMode::Invalid == snapshot()->mode())
			{
				retry.m_services = m_services;
			}
			ProviderPlan plan = m_plan;
			return install(retry, plan, false);
		});
	}

	Result<UpdateReceipt> CapabilityRuntime::deactivate(uint64_t now)
	{
		return dispatch(now, [this]() -> Result<UpdateReceipt>
		{
			Result<Unit> stopped = m_manager.deactivateBody();
			if (!stopped.ok())
			{
				return stopped.error();
			}
			m_assembler.clearProviders();
			m_services.clear();
			m_input.reset();
			m_plan = ProviderPlan{};
			return accepted(m_registry.reset(RegistryMode::Empty, {}, m_now));
		});
	}

	Result<UpdateReceipt> CapabilityRuntime::close(uint64_t now)
	{
		return dispatch(now, [this]()
		{
			m_assembler.clearProviders();
			m_services.clear();
			m_input.reset();
			m_publisher.clear();
			return accepted(m_registry.reset(RegistryMode::Closed, {}, m_now));
		});
	}

	Result<_TySnapshot> CapabilityRuntime::read(uint64_t now)
	{
		if (m_writing)
		{
			return Error("REGISTRY_REENTRANT_READ", "Use the committed callback snapshot");
		}
		Result<UpdateReceipt> updated = tick(now);
		if (!updated.ok())
		{
			return updated.error();
		}
		return snapshot();
	}

	Result<RequestAssessment> CapabilityRuntime::evaluateRequest(const InstanceHandle& handle, const DefinitionKey& requirement, const std::vector<Argument>& args, uint64_t now)
	{
		if (m_writing)
		{
			return Error("REGISTRY_REENTRANT_READ", "Use the committed callback snapshot");
		}
		AssessmentContext ctx;
		Result<UpdateReceipt> current = dispatch(now, [this, &ctx]()
		{
			return refresh(false, false, &ctx);
		});
		if (!current.ok())
		{
			return current.error();
		}
		Result<RegistryEntry> entry = snapshot()->get(handle);
		if (!entry.ok())
		{
			return entry.error();
		}
		return entry.value().m_instance.evaluateRequest(ctx, requirement, args);
	}

	Result<ResolutionFrame> CapabilityRuntime::captureResolutionFrame(uint64_t now)
	{
		if (m_writing)
		{
			return Error("REGISTRY_REENTRANT_READ", "Use the committed callback snapshot");
		}
		ResolutionFrame frame;
		frame.m_owner = m_owner;
		Result<UpdateReceipt> updated = dispatch(now, [this, &frame]()
		{
			UpdateReceipt receipt = refresh(false, false, &frame.m_context);
			frame.m_snapshot = snapshot();
			return receipt;
		});
		if (!updated.ok())
		{
			return updated.error();
		}
		const RegistrySnapshot& view = *frame.m_snapshot;
		Result<Unit> ready = view.readable();
		if (!ready.ok())
		{
			return ready.error();
		}
		const AssessmentContext& ctx = frame.m_context;
		if (!ctx.m_body.has_value() || !ctx.m_body->isActive() || now != ctx.m_now || view.scope() != scopeOf(ctx) || view.observedBodyRevision() != ctx.m_body->getState().m_revision)
		{
			return Error("RESOLUTION_INCONSISTENT", "Snapshot and sampling context differ");
		}
		frame.m_diagnostics = std::move(updated).value().m_diagnostics;
		return frame;
	}

	Result<ResolutionReport> CapabilityRuntime::probe(const ResolutionRequest& req, uint64_t now)
	{
		Result<Unit> valid = CapabilityResolver::validate(req);
		if (!valid.ok())
		{
			return valid.error();
		}
		Result<ResolutionFrame> frame = captureResolutionFrame(now);
		if (!frame.ok())
		{
			return frame.error();
		}
		return CapabilityResolver::probe(frame.value(), req, m_policy);
	}

	Result<ResolutionDecision> CapabilityRuntime::resolve(const ResolutionRequest& req, uint64_t now)
	{
		Result<Unit> valid = CapabilityResolver::validate(req);
		if (!valid.ok())
		{
			return valid.error();
		}
		Result<ResolutionFrame> frame = captureResolutionFrame(now);
		if (!frame.ok())
		{
			return frame.error();
		}
		return CapabilityResolver::select(frame.value(), req, m_policy);
	}

	Result<RevalidationReport> CapabilityRuntime::revalidate(const BindingProposal& proposal, uint64_t now)
	{
		Result<ResolutionFrame> frame = captureResolutionFrame(now);
		if (!frame.ok())
		{
			return frame.error();
		}
		return CapabilityResolver::revalidate(frame.value(), proposal, m_policy);
	}
}

#include <limits>
#include <robotmind/capability/registry.h>

namespace robotmind
{
	RegistryScope scopeOf(const AssessmentContext& ctx)
	{
		if (!ctx.m_body.has_value())
		{
			return {};
		}
		return { ctx.m_session, ctx.m_body->getId(), ctx.m_body->getEpoch(), ctx.m_body->getRevision() };
	}

	namespace
	{
		_TyStamps capture(const AssessmentContext& ctx)
		{
			_TyStamps stamps;
			for (const auto& device : ctx.m_body->getDevices())
			{
				const DeviceState& state = device.getState();
				stamps.emplace(SourceKey::device(device.getId()), SourceStamp{ state.m_revision, state.m_last_update, 0 });
			}
			for (const auto& [id, p] : ctx.m_providers)
			{
				stamps.emplace(SourceKey::provider(id, p.m_generation), SourceStamp{ p.m_revision, p.m_sample_time, static_cast<int>(p.m_phase) });
			}
			for (const auto& [id, svc] : ctx.m_services)
			{
				stamps.emplace(SourceKey::service(id, svc.m_contract), SourceStamp{ svc.m_revision, svc.m_sample_time, svc.m_online.has_value() ? static_cast<int>(*svc.m_online) : -1 });
			}
			return stamps;
		}
	}

	// XEngine CTimerManager's deadline + task-id ordering, on a caller-driven clock.
	// Explicit cancellation keeps the number of live deadlines bounded by the entry count.
	void ExpirySchedule::cancel(const RegistryEntry& entry)
	{
		if (entry.m_next_check.has_value())
		{
			m_due.erase({ *entry.m_next_check, entry.m_token });
		}
	}

	void ExpirySchedule::schedule(RegistryEntry& entry, uint64_t now, std::optional<uint64_t> maxAge)
	{
		entry.m_next_check.reset();
		for (const auto& [key, stamp] : entry.m_evidence)
		{
			if (!stamp.m_sample.has_value())
			{
				continue;
			}
			uint64_t due = *stamp.m_sample;
			if (due <= now)
			{
				if (!maxAge.has_value() || *maxAge <= now - due || *maxAge > std::numeric_limits<uint64_t>::max() - due)
				{
					continue;
				}
				due += *maxAge;
			}
			entry.m_next_check = std::min(due, entry.m_next_check.value_or(due));
		}
		if (entry.m_next_check.has_value())
		{
			m_due.emplace(std::make_pair(*entry.m_next_check, entry.m_token), entry.m_instance.getKey());
		}
	}

	size_t ExpirySchedule::collect(uint64_t now, const _TyEntries& entries, _TyKeys& dirty)
	{
		size_t count = 0;
		while (!m_due.empty() && m_due.begin()->first.first <= now)
		{
			const auto first = m_due.begin();
			const auto mIter = entries.find(first->second);
			if (entries.end() != mIter && first->first.second == mIter->second.m_token)
			{
				dirty.insert(first->second);
				++count;
			}
			m_due.erase(first);
		}
		return count;
	}

	UpdateReceipt CapabilityRegistry::publish(std::shared_ptr<RegistrySnapshot> next, UpdateReceipt receipt, bool structural, uint64_t now)
	{
		receipt.m_before = m_current->revision();
		receipt.m_after = receipt.m_before + 1;
		receipt.m_published = true;
		receipt.m_mode = next->m_mode;
		next->m_revision = receipt.m_after;
		next->m_structure_revision = m_current->structureRevision() + structural;
		next->m_published_at = now;
		m_current = std::move(next);
		return receipt;
	}

	UpdateReceipt CapabilityRegistry::reset(RegistryMode mode, const RegistryScope& scope, uint64_t now, std::optional<Error> error)
	{
		UpdateReceipt receipt;
		receipt.m_before = receipt.m_after = m_current->revision();
		receipt.m_mode = mode;
		if (error.has_value())
		{
			receipt.m_diagnostics.push_back(*error);
		}
		if (mode == m_current->mode() && scope == m_current->scope() && !error.has_value())
		{
			return receipt;
		}
		std::shared_ptr<RegistrySnapshot> next = std::make_shared<RegistrySnapshot>();
		next->m_mode = mode;
		next->m_scope = scope;
		next->m_diagnostic = std::move(error);
		m_stamps.clear();
		m_schedule = ExpirySchedule{};
		return publish(std::move(next), std::move(receipt), true, now);
	}

	UpdateReceipt CapabilityRegistry::synchronize(const AssessmentContext& ctx, const AssemblyReport* report, const std::string& replaceId, bool force)
	{
		RegistryScope scope = scopeOf(ctx);
		uint64_t now = ctx.m_now;
		auto fail = [&](const Error& err)
		{
			return reset(RegistryMode::Invalid, scope, now, err);
		};
		if (!ctx.m_body.has_value())
		{
			return reset(RegistryMode::Empty, {}, now);
		}
		const RegistrySnapshot& old = *m_current;
		bool full = nullptr != report && replaceId.empty();
		bool structure = nullptr != report;
		UpdateReceipt receipt;
		receipt.m_before = receipt.m_after = old.revision();
		receipt.m_mode = old.mode();
		if (!full && (old.scope() != scope || RegistryMode::Ready != old.mode()))
		{
			if (old.scope() != scope)
			{
				return reset(RegistryMode::Pending, scope, now);
			}
			return receipt;
		}
		if (structure && !report->m_validation.valid())
		{
			return fail(report->m_validation.m_errors.front());
		}
		std::map<std::string, uint64_t> generations;
		for (const auto& [id, p] : ctx.m_providers)
		{
			if (id != p.m_id || scope.m_body_id != p.m_body_id || scope.m_epoch != p.m_epoch || ProviderPhase::Retired == p.m_phase)
			{
				return fail(Error("REGISTRY_SCOPE_MISMATCH", "Unexpected provider", id));
			}
			generations.emplace(id, p.m_generation);
		}
		if (!full)
		{
			std::map<std::string, uint64_t> expected = old.providers();
			if (!replaceId.empty())
			{
				expected.erase(replaceId);
				const auto replacement = generations.find(replaceId);
				if (generations.end() != replacement)
				{
					expected.emplace(*replacement);
				}
			}
			if (expected != generations)
			{
				return fail(Error("REGISTRY_SCOPE_MISMATCH", "Unexpected provider membership"));
			}
		}
		_TyStamps stamps = capture(ctx);
		_TyKeys dirty;
		auto mark = [&](const SourceKey& source)
		{
			SourceKey bucket = SourceKind::Service == source.m_kind ? SourceKey::service(source.m_id) : source;
			const _TyKeys& keys = old.index().dependents(bucket);
			dirty.insert(keys.begin(), keys.end());
		};
		if (!full)
		{
			for (const auto& [source, stamp] : stamps)
			{
				const auto previous = m_stamps.find(source);
				if (m_stamps.end() == previous)
				{
					mark(source);
					continue;
				}
				const SourceStamp& last = previous->second;
				if (last == stamp)
				{
					continue;
				}
				if (stamp.m_revision <= last.m_revision || stamp.m_sample < last.m_sample)
				{
					return fail(Error("SOURCE_VERSION_CONFLICT", "Revision or sample time inconsistent", source.m_id));
				}
				mark(source);
			}
			for (const auto& [source, stamp] : m_stamps)
			{
				if (!container::with(stamps, source))
				{
					mark(source);
				}
			}
		}
		bool policy = m_age != ctx.m_max_age;
		uint64_t bodyRevision = ctx.m_body->getState().m_revision;
		if (!structure && !force && !policy && !m_schedule.due(now) && stamps == m_stamps && bodyRevision == old.observedBodyRevision())
		{
			return receipt;
		}
		ExpirySchedule schedule = full ? ExpirySchedule{} : m_schedule;
		if (!full)
		{
			receipt.m_expired = schedule.collect(now, old.entries(), dirty);
		}

		std::shared_ptr<RegistrySnapshot> next = full ? std::make_shared<RegistrySnapshot>() : std::make_shared<RegistrySnapshot>(old);
		next->m_mode = RegistryMode::Ready;
		next->m_scope = scope;
		next->m_providers = std::move(generations);
		next->m_body_revision = bodyRevision;
		if (!replaceId.empty())
		{
			const _TyKeys& removed = old.index().dependents(SourceKey::provider(replaceId));
			for (const auto& key : removed)
			{
				const RegistryEntry& entry = old.entries().at(key);
				schedule.cancel(entry);
				const auto bucket = next->m_definitions.find(entry.m_instance.getDefinitionKey());
				if (next->m_definitions.end() == bucket)
				{
					return fail(Error("REGISTRY_INDEX_INCONSISTENT", "Missing definition bucket"));
				}
				bucket->second.erase(key);
				if (bucket->second.empty())
				{
					next->m_definitions.erase(bucket);
				}
				next->m_index.detach(key);
				next->m_entries.erase(key);
				dirty.erase(key);
			}
		}
		if (structure)
		{
			for (const auto& instance : report->m_instances)
			{
				const InstanceKey& key = instance.getKey();
				if ((!replaceId.empty() && replaceId != key.m_provider_id) || !instance.checkScope(ctx).ok())
				{
					return fail(Error("REGISTRY_SCOPE_MISMATCH", "Obsolete instance", key.m_export_id));
				}
				Result<Unit> attached = next->m_index.attach(instance);
				if (!attached.ok())
				{
					return fail(attached.error());
				}
				next->m_entries.emplace(key, RegistryEntry{ instance, {}, {}, 0, {} });
				next->m_definitions[instance.getDefinitionKey()].insert(key);
				dirty.insert(key);
			}
		}

		auto rebuild = [&]()
		{
			++receipt.m_rebuilt;
			next->m_index = DependencyIndex{};
			next->m_definitions.clear();
			schedule = ExpirySchedule{};
			for (const auto& [key, entry] : next->m_entries)
			{
				if (!next->m_index.attach(entry.m_instance).ok())
				{
					return false;
				}
				next->m_definitions[entry.m_instance.getDefinitionKey()].insert(key);
				dirty.insert(key);
			}
			return true;
		};
		if (force && !rebuild())
		{
			return fail(Error("REGISTRY_INDEX_INCONSISTENT", "Could not reconstruct indexes"));
		}
		if (policy)
		{
			for (const auto& [key, entry] : next->m_entries)
			{
				dirty.insert(key);
			}
		}
		auto evaluate = [&]() -> Result<Unit>
		{
			receipt.m_affected = dirty.size();
			for (const auto& key : dirty)
			{
				const auto mIter = next->m_entries.find(key);
				if (next->m_entries.end() == mIter)
				{
					return Error("REGISTRY_INDEX_INCONSISTENT", "Orphan index entry");
				}
				RegistryEntry& entry = mIter->second;
				++receipt.m_evaluated;
				Result<Assessment> assessment = entry.m_instance.assess(ctx);
				if (!assessment.ok())
				{
					return assessment.error();
				}
				if (structure && Availability::Stale == assessment.value().m_status && (full || replaceId == key.m_provider_id))
				{
					return Error("REGISTRY_SCOPE_MISMATCH", "New offer is stale", key.m_export_id);
				}
				schedule.cancel(entry);
				entry.m_assessment = std::move(assessment).value();
				entry.m_token = ++m_token;
				entry.m_evidence.clear();
				for (const auto& [source, roles] : next->m_index.dependencies(key))
				{
					const auto stamp = stamps.find(source);
					if (stamps.end() != stamp)
					{
						entry.m_evidence.emplace(*stamp);
					}
				}
				schedule.schedule(entry, now, ctx.m_max_age);
			}
			return Unit{};
		};
		Result<Unit> result = evaluate();
		if (!result.ok() || ((structure || force) && !next->verify()))
		{
			dirty.clear();
			if (!rebuild())
			{
				return fail(Error("REGISTRY_INDEX_INCONSISTENT", "Rebuild failed"));
			}
			result = evaluate();
			if (!result.ok())
			{
				return fail(result.error());
			}
			if (!next->verify())
			{
				return fail(Error("REGISTRY_INDEX_INCONSISTENT", "Verification failed"));
			}
		}
		m_stamps = std::move(stamps);
		m_schedule = std::move(schedule);
		m_age = ctx.m_max_age;
		return publish(std::move(next), std::move(receipt), structure, now);
	}
}

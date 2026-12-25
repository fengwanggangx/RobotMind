#include <limits>
#include <robotmind/capability/resolver.h>

namespace robotmind
{
	namespace
	{
		ResolutionStamp stampOf(const ResolutionFrame& frame, const SelectionPolicy& policy)
		{
			const RegistrySnapshot& view = *frame.snapshot();
			const AssessmentContext& ctx = frame.context();
			return { view.scope(), view.revision(), view.structureRevision(), view.observedBodyRevision(), ctx.m_now, ctx.m_max_age, policy.id(), policy.revision() };
		}

		bool sameAssessment(const Assessment& a, const Assessment& b)
		{
			return a.m_key == b.m_key && a.m_status == b.m_status && a.m_reasons == b.m_reasons && a.m_versions == b.m_versions && a.m_valid_until == b.m_valid_until;
		}

		class CandidateEvaluator
		{
			CandidateReport m_item;

			void reject(const std::string& stage, const Error& error, Availability status = Availability::Unavailable, const std::optional<Reason>& reason = {})
			{
				m_item.m_issues.push_back({ stage, error, reason });
				if (Availability::Unknown == status)
				{
					m_item.m_unknown = true;
				}
				else if (Availability::Busy == status)
				{
					m_item.m_busy = true;
				}
				else
				{
					m_item.m_blocked = true;
				}
			}

			void demand(const LimitDemand& need)
			{
				const std::string& key = need.m_key;
				CheckResult& check = m_item.m_checks["limit/" + key];
				check = CheckResult::Fail;
				const auto mIter = m_item.m_limits.find(key);
				if (m_item.m_limits.end() == mIter)
				{
					reject("limit", Error("LIMIT_UNSUPPORTED", "No declared limit", key));
					return;
				}
				const EffectiveLimit& limit = mIter->second;
				const Range& range = limit.m_range;
				if (need.m_kind != limit.m_spec.m_kind)
				{
					reject("limit", Error("LIMIT_KIND_MISMATCH", "Limit kind differs", key));
					return;
				}
				if (need.m_unit != limit.m_spec.m_unit)
				{
					reject("limit", Error("LIMIT_UNIT_MISMATCH", "Expected " + limit.m_spec.m_unit, key, "", need.m_unit));
					return;
				}
				if (!limit.m_known || limit.m_sources.empty() || ("rated_payload_kg" == key && !range.m_max.has_value()) || (LimitKind::Permission == need.m_kind && !range.m_allowed.has_value()))
				{
					check = CheckResult::Unknown;
					reject("limit", Error("LIMIT_UNKNOWN", "Missing limit evidence", key), Availability::Unknown);
					return;
				}
				bool pass = false;
				std::string requested;
				switch (need.m_kind)
				{
				case LimitKind::Interval: {
					double value = std::get<double>(need.m_value);
					pass = !range.below(value) && !range.above(value);
					requested = std::to_string(value) + " " + need.m_unit;
					break;
				}
				case LimitKind::Choices:
					requested = std::get<std::string>(need.m_value);
					pass = container::with(range.m_choices, requested);
					break;
				case LimitKind::Permission:
					requested = "allowed";
					pass = *range.m_allowed;
					break;
				}
				if (pass)
				{
					check = CheckResult::Pass;
				}
				else
				{
					reject("limit", Error("LIMIT_VIOLATION", "Demand outside effective limit", key, "", requested));
				}
			}

		public:
			Result<CandidateReport> evaluate(const ResolutionFrame& frame, const ResolutionRequest& req, const InstanceHandle& handle, const RegistryEntry& entry)
			{
				const CapabilityInstance& instance = entry.m_instance;
				const CapabilityRequirement& need = req.m_requirement;
				Result<RequestAssessment> evaluated = instance.evaluateRequest(frame.context(), need.m_minimum, need.m_args);
				if (!evaluated.ok())
				{
					return evaluated.error();
				}
				m_item.m_assessment = std::move(evaluated).value();
				const RequestAssessment& result = m_item.m_assessment;
				const Assessment& state = result.m_availability;
				if (handle.m_key != instance.getKey() || !sameAssessment(state, entry.m_assessment))
				{
					return Error("RESOLUTION_INCONSISTENT", "Cached assessment differs", handle.m_key.m_export_id, handle.m_key.m_provider_id);
				}
				m_item.m_handle = handle;
				m_item.m_definition = instance.getDefinitionKey();
				m_item.m_implementation = instance.getImplementationVersion();
				m_item.m_resources = instance.getResourceClaims();
				m_item.m_limits = instance.getLimits();
				for (const auto& reason : state.m_reasons)
				{
					reject("availability", Error(reason.m_code, toString(reason.m_status), reason.m_role, reason.m_id), reason.m_status, reason);
				}
				bool stale = Availability::Stale == state.m_status;
				bool skipped = stale || !result.m_contract_match;
				bool checked = result.m_limits_checked;
				bool unknownLimit = false;
				for (const auto& [key, limit] : m_item.m_limits)
				{
					if (!limit.m_known)
					{
						unknownLimit = true;
					}
				}
				for (const auto& err : result.m_errors)
				{
					bool expired = "EVIDENCE_EXPIRED" == err.m_code;
					bool range = "OUT_OF_RANGE" == err.m_code && !err.m_related_id.empty();

					reject(range ? "range" : "input", err, expired ? Availability::Unknown : Availability::Unavailable);
				}
				auto& checks = m_item.m_checks;
				checks["availability"] = Availability::Available == state.m_status ? CheckResult::Pass : (Availability::Unknown == state.m_status ? CheckResult::Unknown : CheckResult::Fail);
				checks["contract"] = stale ? CheckResult::NotEvaluated : (result.m_contract_match ? CheckResult::Pass : CheckResult::Fail);
				checks["input"] = skipped ? CheckResult::NotEvaluated : (result.m_input_valid ? CheckResult::Pass : CheckResult::Fail);
				checks["range"] = !checked ? CheckResult::NotEvaluated : (result.m_limit_match ? CheckResult::Pass : (unknownLimit ? CheckResult::Unknown : CheckResult::Fail));
				for (const auto& limit : need.m_limits)
				{
					demand(limit);
				}
				const ExecutionTraits& traits = instance.getDefinition().getExecutionTraits();
				const TraitDemand& required = need.m_traits;
				bool allowed = container::with(required.m_effects, traits.m_effect) && container::with(required.m_cancellation, traits.m_cancel) && (!required.m_require_repeatable || traits.m_repeatable);
				checks["traits"] = allowed ? CheckResult::Pass : CheckResult::Fail;
				if (!allowed)
				{
					reject("traits", Error("TRAIT_MISMATCH", "Execution traits not permitted"));
				}
				const ResolutionOptions& opts = req.m_options;
				bool excluded = container::with(opts.m_excluded, handle);
				bool mismatched = opts.m_required.has_value() && *opts.m_required != handle;
				checks["binding"] = excluded || mismatched ? CheckResult::Fail : CheckResult::Pass;
				if (excluded)
				{
					reject("binding", Error("EXCLUDED_HANDLE", "Explicitly excluded"));
				}
				if (mismatched)
				{
					reject("binding", Error("NOT_REQUIRED_HANDLE", "Another instance required"));
				}
				m_item.m_eligible = result.m_eligible && Availability::Available == state.m_status && m_item.m_issues.empty();
				return std::move(m_item);
			}
		};

		class CandidateRanker
		{
			static std::string difference(const RankKey& winner, const RankKey& other)
			{
				if (winner.m_penalty != other.m_penalty)
				{
					return "preference";
				}
				if (winner.m_cost != other.m_cost)
				{
					return "cost";
				}
				return "instance_key";
			}

		public:
			static void rank(ResolutionReport& report, const ResolutionOptions& opts, const SelectionPolicy& policy)
			{
				std::vector<size_t> order;
				bool wait = false, unknown = false, matched = false;
				auto& items = report.m_candidates;
				for (size_t i = 0; i < items.size(); ++i)
				{
					CandidateReport& item = items[i];
					std::set<std::string> codes;
					for (const auto& issue : item.m_issues)
					{
						if (codes.insert(issue.m_error.m_code).second)
						{
							++report.m_reason_counts[issue.m_error.m_code];
						}
					}
					bool preferred = opts.m_preferred == item.m_handle;
					matched = matched || preferred;
					if (!item.m_eligible)
					{
						if (!item.m_blocked)
						{
							wait = wait || (item.m_busy && !item.m_unknown);
							unknown = unknown || item.m_unknown;
						}
						continue;
					}
					const InstanceKey& key = item.m_handle.m_key;
					bool overridden = false;
					uint32_t cost = policy.cost({ item.m_definition, key.m_provider_id, key.m_export_id }, overridden);
					item.m_rank = RankKey{ opts.m_preferred.has_value() && !preferred ? 1u : 0u, cost, key, overridden };
					order.push_back(i);
				}
				if (opts.m_preferred.has_value() && !matched)
				{
					report.m_diagnostics.emplace_back("PREFERENCE_MISSED", "Preferred instance missing");
				}
				if (order.empty())
				{
					report.m_status = wait ? ResolutionStatus::WaitResource : (unknown ? ResolutionStatus::NeedEvidence : ResolutionStatus::NoEligible);
					return;
				}
				std::sort(order.begin(), order.end(), [&items](size_t a, size_t b)
				{
					return *items[a].m_rank < *items[b].m_rank;
				});
				CandidateReport& winner = items[order.front()];
				for (size_t i : order)
				{
					CandidateReport& item = items[i];
					report.m_order.push_back(item.m_handle);
					item.m_position = report.m_order.size();
					item.m_deciding_field = difference(*winner.m_rank, *item.m_rank);
				}
				winner.m_deciding_field = 1 == order.size() ? "sole_eligible" : items[order[1]].m_deciding_field;
				report.m_status = ResolutionStatus::Selected;
				report.m_selected = winner.m_handle;
			}
		};
	}

	Result<ResolutionReport> CapabilityResolver::probe(const ResolutionFrame& frame, const ResolutionRequest& req, const SelectionPolicy& policy)
	{
		Result<Unit> valid = validate(req);
		if (!valid.ok())
		{
			return valid.error();
		}
		const RegistrySnapshot& view = *frame.snapshot();
		ResolutionReport report;
		report.m_request_id = req.m_request_id;
		report.m_stamp = stampOf(frame, policy);
		report.m_diagnostics = frame.diagnostics();
		const ResolutionOptions& opts = req.m_options;
		const DefinitionKey& minimum = req.m_requirement.m_minimum;
		if (opts.m_deadline.has_value() && report.m_stamp.m_now >= *opts.m_deadline)
		{
			report.m_status = ResolutionStatus::DeadlineExceeded;
			return report;
		}
		if (opts.m_expected_scope.has_value() && *opts.m_expected_scope != view.scope())
		{
			report.m_status = ResolutionStatus::ScopeChanged;
			return report;
		}
		if (opts.m_required.has_value())
		{
			Result<RegistryEntry> pinned = view.get(*opts.m_required);
			if (!pinned.ok() || !pinned.value().m_instance.getDefinitionKey().supports(minimum))
			{
				report.m_status = ResolutionStatus::RequiredBindingLost;
				report.m_diagnostics.push_back(pinned.ok() ? Error("CAPABILITY_VERSION_MISMATCH", "Pinned contract differs") : pinned.error());
				return report;
			}
		}
		Result<QueryResult> found = view.find(minimum, false);
		if (!found.ok())
		{
			if ("NO_CAPABILITY" != found.error().m_code)
			{
				return found.error();
			}
			for (const auto& [key, entry] : view.entries())
			{
				const DefinitionKey& def = entry.m_instance.getDefinitionKey();
				if (def.m_name == minimum.m_name)
				{
					report.m_versions.insert(def);
				}
			}
			report.m_status = report.m_versions.empty() ? ResolutionStatus::NoCapability : ResolutionStatus::VersionMismatch;
			return report;
		}
		auto handles = std::move(found).value().m_items;
		std::sort(handles.begin(), handles.end(), [](const InstanceHandle& a, const InstanceHandle& b)
		{
			return KeyOrder{}(a.m_key, b.m_key);
		});
		report.m_candidates.reserve(handles.size());
		for (const auto& handle : handles)
		{
			Result<RegistryEntry> entry = view.get(handle);
			if (!entry.ok() || !entry.value().m_instance.getDefinitionKey().supports(minimum))
			{
				return Error("RESOLUTION_INCONSISTENT", "Definition index mismatch");
			}
			Result<CandidateReport> candidate = CandidateEvaluator{}.evaluate(frame, req, handle, entry.value());
			if (!candidate.ok())
			{
				return candidate.error();
			}
			report.m_versions.insert(candidate.value().m_definition);
			report.m_candidates.push_back(std::move(candidate).value());
		}
		CandidateRanker::rank(report, opts, policy);
		return report;
	}

	BindingProposal::BindingProposal(const ResolutionFrame& frame, const SelectionPolicy& policy, const ResolutionRequest& req, const ResolutionStamp& stamp, const RegistryEntry& entry, _TyValues&& inputs) : m_owner(frame.m_owner), m_policy(policy), m_request(req), m_stamp(stamp), m_entry(entry), m_inputs(std::move(inputs)), m_valid_before(req.m_options.m_deadline)
	{
		const Assessment& state = entry.m_assessment;
		if (state.m_valid_until.has_value() && (!m_valid_before.has_value() || *state.m_valid_until < *m_valid_before))
		{
			m_valid_before = state.m_valid_until;
		}
		if (!stamp.m_max_age.has_value())
		{
			return;
		}
		uint64_t age = *stamp.m_max_age;
		for (const auto& param : entry.m_instance.getDefinition().getInputs())
		{
			if ((FieldType::Frame != param.m_type && FieldType::Pose != param.m_type) || !container::with(m_inputs, param.m_name))
			{
				continue;
			}
			const _TyValues& fields = std::get<_TyValues>(m_inputs.at(param.m_name).m_value);
			uint64_t sample = static_cast<uint64_t>(std::get<int64_t>(fields.at("sample_time_ms").m_value));
			if (sample <= std::numeric_limits<uint64_t>::max() - age && (!m_valid_before.has_value() || sample + age < *m_valid_before))
			{
				m_valid_before = sample + age;
			}
		}
	}

	Result<BindingProposal> CapabilityResolver::bind(const ResolutionFrame& frame, const ResolutionRequest& req, const SelectionPolicy& policy, const ResolutionStamp& stamp, const RegistryEntry& entry)
	{
		Result<_TyValues> inputs = entry.m_instance.getDefinition().validateInput(req.m_requirement.m_args);
		if (!inputs.ok())
		{
			return Error("RESOLUTION_INCONSISTENT", "Cannot normalize selected request");
		}
		return BindingProposal(frame, policy, req, stamp, entry, std::move(inputs).value());
	}

	Result<ResolutionDecision> CapabilityResolver::select(const ResolutionFrame& frame, const ResolutionRequest& req, const SelectionPolicy& policy)
	{
		Result<ResolutionReport> result = probe(frame, req, policy);
		if (!result.ok())
		{
			return result.error();
		}
		ResolutionDecision decision{ std::move(result).value(), {} };
		const ResolutionReport& report = decision.m_report;
		if (report.m_selected.has_value())
		{
			const RegistryEntry& entry = frame.snapshot()->entries().at(report.m_selected->m_key);
			Result<BindingProposal> proposal = bind(frame, req, policy, report.m_stamp, entry);
			if (!proposal.ok())
			{
				return proposal.error();
			}
			decision.m_proposal = std::move(proposal).value();
		}
		return decision;
	}

	namespace
	{
		bool sameBinding(const CapabilityInstance& a, const CapabilityInstance& b)
		{
			if (a.getDefinitionKey() != b.getDefinitionKey() || a.getImplementationVersion() != b.getImplementationVersion() || a.getResourceClaims() != b.getResourceClaims() || a.getServiceRefs() != b.getServiceRefs())
			{
				return false;
			}
			const auto& devices = b.getDeviceRefs();
			const auto& limits = b.getLimits();
			if (a.getDeviceRefs().size() != devices.size() || a.getLimits().size() != limits.size())
			{
				return false;
			}
			for (const auto& [role, device] : a.getDeviceRefs())
			{
				const auto mIter = devices.find(role);
				if (devices.end() == mIter)
				{
					return false;
				}
				const BoundDevice& other = mIter->second;
				if (device.m_node != other.m_node || device.m_ref.m_device_id != other.m_ref.m_device_id || device.m_ref.m_body_id != other.m_ref.m_body_id || device.m_ref.m_epoch != other.m_ref.m_epoch)
				{
					return false;
				}
			}
			for (const auto& [key, limit] : a.getLimits())
			{
				const auto mIter = limits.find(key);
				if (limits.end() == mIter)
				{
					return false;
				}
				const EffectiveLimit& other = mIter->second;
				if (limit.m_known != other.m_known || limit.m_spec.m_kind != other.m_spec.m_kind || limit.m_spec.m_unit != other.m_spec.m_unit || limit.m_spec.m_parameter != other.m_spec.m_parameter || limit.m_range != other.m_range)
				{
					return false;
				}
			}
			return true;
		}
	}

	Result<RevalidationReport> CapabilityResolver::revalidate(const ResolutionFrame& frame, const BindingProposal& proposal, const SelectionPolicy& policy)
	{
		RevalidationReport report{ proposal.handle(), stampOf(frame, policy), frame.diagnostics(), {}, {} };
		if (frame.m_owner != proposal.m_owner || report.m_stamp.m_scope != proposal.m_stamp.m_scope)
		{
			report.m_diagnostics.emplace_back("SCOPE_CHANGED", "Session or body changed");
			return report;
		}
		uint64_t now = report.m_stamp.m_now;
		if (now < proposal.m_stamp.m_now)
		{
			return Error("CLOCK_REGRESSION", "Frame predates binding");
		}
		if (proposal.m_valid_before.has_value() && now >= *proposal.m_valid_before)
		{
			report.m_diagnostics.emplace_back("PROPOSAL_EXPIRED", "Original validity window ended");
			return report;
		}
		if (policy != proposal.m_policy)
		{
			report.m_diagnostics.emplace_back("POLICY_CHANGED", "Policy changed");
			return report;
		}
		Result<RegistryEntry> entry = frame.snapshot()->get(report.m_original);
		if (!entry.ok())
		{
			report.m_diagnostics.push_back(entry.error());
			return report;
		}
		if (!sameBinding(proposal.m_entry.m_instance, entry.value().m_instance))
		{
			report.m_diagnostics.emplace_back("BINDING_CHANGED", "Binding semantics changed");
			return report;
		}
		// Only the original handle may be renewed. Never rerank or implicitly switch tools.
		Result<CandidateReport> current = CandidateEvaluator{}.evaluate(frame, proposal.m_request, report.m_original, entry.value());
		if (!current.ok())
		{
			return current.error();
		}
		report.m_candidate = std::move(current).value();
		if (report.m_candidate->m_eligible)
		{
			Result<BindingProposal> renewed = bind(frame, proposal.m_request, policy, report.m_stamp, entry.value());
			if (!renewed.ok())
			{
				return renewed.error();
			}
			report.m_proposal = std::move(renewed).value();
		}
		return report;
	}
}

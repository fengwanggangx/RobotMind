#pragma once
#include <robotmind/ports/perception.h>

namespace robotmind::simulation
{
	class FrameSource
	{
	public:
		virtual ~FrameSource() = default;
		virtual world::ObservationBatch capture(uint64_t now) = 0;
	};

	// A single scene and serial command stream share one unconsumed exposure.
	class Perception
	{
		class Capture;
		class Observe;

		struct Frame
		{
			execution::Identity m_owner;
			PropertyValue m_reference;
			world::ObservationBatch m_batch;
		};

		FrameSource& m_source;
		const strategy::BindingProfile& m_profile;
		const world::_TyNames& m_faults;
		std::optional<Frame> m_frame;

	public:
		Perception(FrameSource& source, const strategy::BindingProfile& profile, const world::_TyNames& faults);
		std::unique_ptr<execution::PerceptionEndpoint> bind(const InstanceHandle& instance, const DefinitionKey& operation);
	};
}

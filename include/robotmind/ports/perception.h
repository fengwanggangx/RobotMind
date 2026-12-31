#pragma once
#include <robotmind/ports/command.h>

namespace robotmind::execution
{
	// The serial driver calls finish only for accepted commands. Reset discards pending data.
	class PerceptionEndpoint
	{
		InstanceHandle m_instance;
		DefinitionKey m_operation;

	protected:
		PerceptionEndpoint(const InstanceHandle& instance, const DefinitionKey& operation) : m_instance(instance), m_operation(operation)
		{
		}

	public:
		virtual ~PerceptionEndpoint() = default;

		const InstanceHandle& instance() const
		{
			return m_instance;
		}

		const DefinitionKey& operation() const
		{
			return m_operation;
		}

		virtual void reset() = 0;
		virtual Result<Unit> start(const Command& cmd) = 0;
		virtual Reply finish(const Command& cmd, uint64_t now) = 0;
	};
}

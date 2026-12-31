#pragma once
#include <robotmind/ports/command.h>

namespace robotmind::execution
{
	inline PropertyValue unknownReasons(const ObservationBatch& batch)
	{
		world::_TyNames reasons;
		for (const auto& item : batch.m_items)
		{
			if (!item.m_missing.empty())
			{
				reasons.insert(item.m_missing);
			}
		}
		PropertyValue::_TyArray values;
		for (const auto& reason : reasons)
		{
			values.push_back({ reason });
		}
		return { std::move(values) };
	}
}

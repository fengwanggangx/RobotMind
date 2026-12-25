#pragma once
#include <algorithm>
#include <utility>

// Adapted from XEngine/common/container.h (eb38bdc), with C++20 constraints.
namespace robotmind::container
{
	template <class C, class K>
	bool with(const C& items, const K& key)
	{
		if constexpr (requires { items.find(key); })
		{
			const auto mIter = items.find(key);
			return items.end() != mIter;
		}
		else
		{
			const auto vIter = std::find(items.begin(), items.end(), key);
			return items.end() != vIter;
		}
	}

	template <class C, class Predicate>
	void remove_at(C& items, Predicate&& del)
	{
		const auto vIter = std::remove_if(items.begin(), items.end(), std::forward<Predicate>(del));
		items.erase(vIter, items.end());
	}

	template <class C, class K, class T>
	bool try_vfind(const C& items, const K& key, T& value)
	{
		const auto mIter = items.find(key);
		if (items.end() == mIter)
		{
			return false;
		}
		value = mIter->second;
		return true;
	}
}

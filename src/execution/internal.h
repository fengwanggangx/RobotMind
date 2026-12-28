#pragma once
#include <robotmind/execution/runtime.h>

namespace robotmind::execution
{
	using namespace world;
	using namespace strategy;

	template <class T>
	T take(Result<T>&& result)
	{
		if (!result.ok())
		{
			throw result.error();
		}
		return std::move(result).value();
	}

	inline uint64_t after(uint64_t now, uint64_t duration)
	{
		if (UINT64_MAX - now < duration)
		{
			throw Error("OVERFLOW", "Clock exhausted");
		}
		return now + duration;
	}

	inline std::string endpoint(const InstanceHandle& handle)
	{
		return handle.m_key.m_provider_id + "@" + std::to_string(handle.m_key.m_generation);
	}

	inline std::string names(const _TyNames& keys)
	{
		std::string out;
		for (const auto& key : keys)
		{
			if (!out.empty())
			{
				out += ",";
			}
			out += key;
		}
		return out;
	}

	inline std::string receipt(const Lease& lease)
	{
		std::string out = lease.m_id + "@" + std::to_string(lease.m_revision) + "/" + std::to_string(lease.m_until);
		for (const auto& [key, token] : lease.m_tokens)
		{
			out += " " + key + "#" + std::to_string(token);
		}
		return out;
	}
}

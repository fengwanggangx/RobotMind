#pragma once
#include <charconv>
#include <string>

// XEngine/common/utility.h (eb38bdc), isolated from its trading application.
namespace robotmind::utility
{
	template <typename T>
	bool to_number(const std::string& value, T& result)
	{
		const char* begin = value.data();
		const char* end = begin + value.size();
		std::from_chars_result parsed = std::from_chars(begin, end, result);
		return std::errc{} == parsed.ec && end == parsed.ptr;
	}
}

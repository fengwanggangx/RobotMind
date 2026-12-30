#pragma once
#include <robotmind/domain/world.h>

namespace robotmind::world
{
	inline _TyRotation multiply(const _TyRotation& a, const _TyRotation& b)
	{
		return { a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1], a[3] * b[1] + a[1] * b[3] + a[2] * b[0] - a[0] * b[2], a[3] * b[2] + a[2] * b[3] + a[0] * b[1] - a[1] * b[0], a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2] };
	}

	inline _TyRotation conjugate(const _TyRotation& q)
	{
		return { -q[0], -q[1], -q[2], q[3] };
	}

	inline Pose compose(const Pose& a, const Pose& b)
	{
		const _TyPoint& p = b.m_xyz;
		_TyRotation offset = multiply(multiply(a.m_rotation, { p[0], p[1], p[2], 0 }), conjugate(a.m_rotation));
		return { { offset[0] + a.m_xyz[0], offset[1] + a.m_xyz[1], offset[2] + a.m_xyz[2] }, multiply(a.m_rotation, b.m_rotation), a.m_frame, a.m_calibration };
	}

	inline Pose relative(const Pose& base, const Pose& target)
	{
		Pose delta = target;
		for (size_t index = 0; index < 3; ++index)
		{
			delta.m_xyz[index] -= base.m_xyz[index];
		}
		return compose({ {}, conjugate(base.m_rotation), base.m_frame, base.m_calibration }, delta);
	}

	inline double angle(const Pose& a, const Pose& b)
	{
		double dot = 0;
		for (size_t index = 0; index < 4; ++index)
		{
			dot += a.m_rotation[index] * b.m_rotation[index];
		}
		return a.m_rotation == b.m_rotation ? 0 : 2 * std::acos(std::clamp(std::abs(dot), 0.0, 1.0));
	}

	inline double distance(const Pose& a, const Pose& b)
	{
		return std::hypot(a.m_xyz[0] - b.m_xyz[0], a.m_xyz[1] - b.m_xyz[1], a.m_xyz[2] - b.m_xyz[2]);
	}

	inline bool stable(const Pose& a, const Pose& b, double maxDistance = 0.005)
	{
		if (!std::isfinite(maxDistance) || maxDistance < 0)
		{
			return false;
		}
		if (maxDistance > 1e3)
		{
			return distance(a, b) <= maxDistance;
		}
		int64_t limit = std::llround(maxDistance * 1e6);
		int64_t square = 0;
		for (size_t index = 0; index < 3; ++index)
		{
			double x = a.m_xyz[index], y = b.m_xyz[index];
			if (std::abs(x) > 1e10 || std::abs(y) > 1e10)
			{
				return false;
			}
			int64_t delta = std::llround(x * 1e6) - std::llround(y * 1e6);
			if (std::abs(delta) > limit)
			{
				return false;
			}
			square += delta * delta;
		}
		return square <= limit * limit;
	}
}

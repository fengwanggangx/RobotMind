#include <numeric>
#include <robotmind/adapters/marker.h>
#include <robotmind/domain/geometry.h>

namespace robotmind::vision
{
	namespace
	{
		using execution::Calibration;
		using execution::RgbdFrame;
		using world::_TyPoint;
		using world::_TyRotation;
		using world::Pose;

		struct Region
		{
			size_t m_left, m_top, m_right, m_bottom;
		};

		double dot(const _TyPoint& x, const _TyPoint& y)
		{
			return std::inner_product(x.begin(), x.end(), y.begin(), 0.0);
		}

		bool validTransform(const Pose& pose)
		{
			for (double v : pose.m_xyz)
			{
				if (!std::isfinite(v))
				{
					return false;
				}
			}
			double norm = 0;
			for (double v : pose.m_rotation)
			{
				if (!std::isfinite(v))
				{
					return false;
				}
				norm += v * v;
			}
			return !pose.m_frame.empty() && std::abs(std::sqrt(norm) - 1) <= 1e-6;
		}

		_TyRotation rotation(const _TyPoint& x, const _TyPoint& y)
		{
			_TyPoint z{ x[1] * y[2] - x[2] * y[1], x[2] * y[0] - x[0] * y[2], x[0] * y[1] - x[1] * y[0] };
			std::array<_TyPoint, 3> columns{ x, y, z };
			double trace = x[0] + y[1] + z[2];
			_TyRotation q{ 2 * x[0] - trace, 2 * y[1] - trace, 2 * z[2] - trace, trace };
			size_t i = std::max_element(q.begin(), q.end()) - q.begin();
			q[i] = 0.5 * std::sqrt(1 + q[i]);
			double scale = 0.25 / q[i];
			if (3 == i)
			{
				q[0] = (y[2] - z[1]) * scale;
				q[1] = (z[0] - x[2]) * scale;
				q[2] = (x[1] - y[0]) * scale;
			}
			else
			{
				size_t j = (i + 1) % 3, k = (i + 2) % 3;
				q[j] = (columns[i][j] + columns[j][i]) * scale;
				q[k] = (columns[i][k] + columns[k][i]) * scale;
				q[3] = (columns[j][k] - columns[k][j]) * scale;
			}
			if (q[3] < 0)
			{
				for (auto& value : q)
				{
					value = -value;
				}
			}
			return q;
		}

		// Rank-two Kabsch: QR of the two covariance columns, then the exact
		// 2D polar factor of [a b; 0 d]. The cross product fixes handedness.
		Detection fit(const Calibration& c, const std::array<_TyPoint, 36>& points)
		{
			_TyPoint center{}, x{}, y{};
			std::array<_TyPoint, 36> model{};
			for (size_t i = 0; i < points.size(); ++i)
			{
				model[i] = { (i % 6 - 2.5) * c.m_marker_side / 6, (2.5 - i / 6) * c.m_marker_side / 6, 0 };
				for (size_t j = 0; j < 3; ++j)
				{
					center[j] += points[i][j] / 36;
					x[j] += points[i][j] * model[i][0];
					y[j] += points[i][j] * model[i][1];
				}
			}
			double a = std::sqrt(dot(x, x));
			if (!(a > 1e-12))
			{
				return { {}, "DEGENERATE" };
			}
			for (auto& v : x)
			{
				v /= a;
			}
			double b = dot(x, y);
			for (size_t j = 0; j < 3; ++j)
			{
				y[j] -= b * x[j];
			}
			double d = std::sqrt(dot(y, y));
			if (!(d > 1e-12))
			{
				return { {}, "DEGENERATE" };
			}
			double length = std::hypot(a + d, b);
			for (size_t j = 0; j < 3; ++j)
			{
				double u = x[j], v = y[j] / d;
				x[j] = ((a + d) * u - b * v) / length;
				y[j] = (b * u + (a + d) * v) / length;
			}
			Pose marker{ center, rotation(x, y), "camera", c.m_revision };
			for (size_t i = 0; i < points.size(); ++i)
			{
				if (!(world::distance(compose(marker, Pose{ model[i] }), Pose{ points[i] }) <= 0.004))
				{
					return { {}, "REGISTRATION_ERROR" };
				}
			}
			Pose pose = compose(c.m_table_from_camera, compose(marker, c.m_marker_from_object));
			for (double v : pose.m_xyz)
			{
				if (!std::isfinite(v))
				{
					return { {}, "REGISTRATION_ERROR" };
				}
			}
			return { pose, {} };
		}

		size_t index(size_t i, size_t turn)
		{
			size_t x = i % 6, y = i / 6;
			for (size_t j = 0; j < turn; ++j)
			{
				size_t before = x;
				x = y;
				y = 5 - before;
			}
			return y * 6 + x;
		}

		Detection project(const RgbdFrame& frame, const Region& r, size_t turn)
		{
			const Calibration& c = *frame.m_calibration;
			std::array<_TyPoint, 36> points{};
			for (size_t i = 0; i < points.size(); ++i)
			{
				size_t cell = index(i, turn);
				double u = r.m_left + (cell % 6 + 0.5) * (r.m_right - r.m_left + 1) / 6 - 0.5;
				double v = r.m_top + (cell / 6 + 0.5) * (r.m_bottom - r.m_top + 1) / 6 - 0.5;
				double depth = frame.m_depth[static_cast<size_t>(std::round(v)) * c.m_width + static_cast<size_t>(std::round(u))] * c.m_depth_scale;
				if (!(depth > 0))
				{
					return { {}, "INVALID_DEPTH" };
				}
				points[i] = { (u - c.m_cx) * depth / c.m_fx, (v - c.m_cy) * depth / c.m_fy, depth };
			}
			return fit(c, points);
		}
	}

	Detection detect(const RgbdFrame& frame)
	{
		if (!frame.m_calibration)
		{
			throw Error("INVALID_PAYLOAD", "Missing calibration");
		}
		const Calibration& c = *frame.m_calibration;
		size_t width = c.m_width, height = c.m_height;
		if (0 == width || 0 == height || width > 4096 || height > 4096 || frame.m_rgb.size() != 3 * width * height || frame.m_depth.size() != width * height || 6 != c.m_marker.size() || std::any_of(c.m_marker.begin(), c.m_marker.end(), [](const std::string& row)
		{
			return 6 != row.size();
		}))
		{
			throw Error("INVALID_PAYLOAD", "Invalid frame dimensions");
		}
		if (!std::isfinite(c.m_fx) || !(c.m_fx > 0) || !std::isfinite(c.m_fy) || !(c.m_fy > 0) || !std::isfinite(c.m_cx) || !std::isfinite(c.m_cy) || !std::isfinite(c.m_depth_scale) || !(c.m_depth_scale > 0) || !std::isfinite(c.m_marker_side) || !(c.m_marker_side > 0) || !validTransform(c.m_table_from_camera) || !validTransform(c.m_marker_from_object))
		{
			throw Error("INVALID_PAYLOAD", "Invalid calibration");
		}
		std::vector<uint8_t> dark(width * height);
		for (size_t i = 0; i < dark.size(); ++i)
		{
			dark[i] = frame.m_rgb[3 * i] + frame.m_rgb[3 * i + 1] + frame.m_rgb[3 * i + 2] < 3 * 96;
		}
		std::vector<size_t> queue;
		std::optional<Region> found;
		size_t orientation = 0;
		std::string missing = "NO_MARKER";
		for (size_t start = 0; start < dark.size(); ++start)
		{
			if (0 == dark[start])
			{
				continue;
			}
			queue.clear();
			auto visit = [&](size_t i)
			{
				if (0 != dark[i])
				{
					dark[i] = 0;
					queue.push_back(i);
				}
			};
			visit(start);
			Region r{ start % width, start / width, start % width, start / width };
			for (size_t head = 0; head < queue.size(); ++head)
			{
				size_t i = queue[head], x = i % width, y = i / width;
				r.m_left = std::min(x, r.m_left);
				r.m_right = std::max(x, r.m_right);
				r.m_bottom = std::max(y, r.m_bottom);
				if (0 != x)
				{
					visit(i - 1);
				}
				if (0 != y)
				{
					visit(i - width);
				}
				if (x + 1 < width)
				{
					visit(i + 1);
				}
				if (y + 1 < height)
				{
					visit(i + width);
				}
			}
			size_t w = r.m_right - r.m_left + 1, h = r.m_bottom - r.m_top + 1;
			if (w < 12 || h < 12)
			{
				continue;
			}
			if (std::abs(w * c.m_fy / (h * c.m_fx) - 1) > 0.15)
			{
				if ("WRONG_MARKER" != missing)
				{
					missing = "PARTIAL_MARKER";
				}
				continue;
			}
			std::array<char, 36> bits{};
			for (size_t i = 0; i < bits.size(); ++i)
			{
				size_t x = r.m_left + (2 * (i % 6) + 1) * w / 12, y = r.m_top + (2 * (i / 6) + 1) * h / 12;
				size_t p = 3 * (y * width + x);
				int level = frame.m_rgb[p] + frame.m_rgb[p + 1] + frame.m_rgb[p + 2];
				bits[i] = level < 3 * 96 ? '0' : level > 3 * 200 ? '1'
				                                                 : '?';
			}
			missing = "WRONG_MARKER";
			for (size_t turn = 0; turn < 4; ++turn)
			{
				size_t i = 0;
				while (i < bits.size() && bits[index(i, turn)] == c.m_marker[i / 6][i % 6])
				{
					++i;
				}
				if (i == bits.size())
				{
					if (found.has_value())
					{
						return { {}, "AMBIGUOUS_MARKER" };
					}
					found = r;
					orientation = turn;
				}
			}
		}
		if (!found.has_value())
		{
			return { {}, missing };
		}
		return project(frame, *found, orientation);
	}
}

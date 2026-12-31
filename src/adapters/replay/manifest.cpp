#include "manifest.h"
#include "worldJson.h"
#include <algorithm>
#include <fstream>
#include <numeric>
#ifdef _WIN32
#define NOMINMAX
#include <windows.h>

#include <bcrypt.h>
#else
#include <openssl/evp.h>
#endif

namespace robotmind::replay
{
	namespace
	{
		using namespace world::input;
		using execution::Calibration;
		using execution::RgbdFrame;
		using _TyBytes = std::vector<uint8_t>;
		namespace fs = std::filesystem;

		std::string sha256(_TyBytes& bytes)
		{
			std::array<uint8_t, 32> hash{};
#ifdef _WIN32
			if (0 != BCryptHash(BCRYPT_SHA256_ALG_HANDLE, nullptr, 0, bytes.data(), static_cast<ULONG>(bytes.size()), hash.data(), static_cast<ULONG>(hash.size())))
#else
			unsigned int length = 0;
			if (1 != EVP_Digest(bytes.data(), bytes.size(), hash.data(), &length, EVP_sha256(), nullptr) || hash.size() != length)
#endif
			{
				throw Error("HASH_FAILED", "SHA-256");
			}
			std::string out;
			out.reserve(64);
			for (uint8_t byte : hash)
			{
				out += "0123456789abcdef"[byte >> 4];
				out += "0123456789abcdef"[byte & 15];
			}
			return out;
		}

		_TyBytes read(const fs::path& file, size_t limit, const std::string& path)
		{
			std::error_code ec;
			if (!fs::is_regular_file(fs::symlink_status(file, ec)))
			{
				throw Error("INVALID_FILE", "Expected a regular file", path);
			}
			std::ifstream input(file, std::ios::binary | std::ios::ate);
			std::streamoff size = input.tellg();
			if (size <= 0 || static_cast<uint64_t>(size) > limit)
			{
				throw Error("INVALID_SIZE", "Empty, unreadable or oversized file", path);
			}
			_TyBytes bytes(static_cast<size_t>(size));
			input.seekg(0);
			if (!input.read(reinterpret_cast<char*>(bytes.data()), size) || std::ifstream::traits_type::eof() != input.peek())
			{
				throw Error("INVALID_FILE", "Incomplete or changing file", path);
			}
			return bytes;
		}

		void verify(_TyBytes& bytes, const std::string& expected, const std::string& path)
		{
			std::string actual = sha256(bytes);
			if (expected != actual)
			{
				throw Error("DIGEST_MISMATCH", "Expected " + expected + ", got " + actual, path);
			}
		}

		world::Pose pose(const Value& doc, const char* key, const std::string& frame, uint64_t revision)
		{
			std::string path = std::string("calibration.") + key;
			const Value& transform = field(doc, key, "calibration");
			fields(transform, path, { "xyz_m", "xyzw" });
			world::_TyRotation q = coordinates<4>(transform, "xyzw", path);
			require(std::abs(std::inner_product(q.begin(), q.end(), q.begin(), 0.0) - 1.0) < 1e-6, path + ".xyzw");
			return { coordinates<3>(transform, "xyz_m", path), q, frame, revision };
		}

		std::shared_ptr<const Calibration> calibration(const Config& cfg, const std::string& digest)
		{
			_TyBytes bytes = read(cfg.m_manifest.parent_path() / "calibration.json", 65536, "calibration");
			verify(bytes, digest, "$.calibration_sha256");
			rapidjson::Document doc = parse(std::string(bytes.begin(), bytes.end()));
			std::string path = "calibration";
			fields(doc, path, { "revision", "camera", "frame", "size_px", "pixel_centers", "color", "depth", "depth_scale_m", "alignment", "fx", "fy", "cx", "cy", "table_from_camera", "marker_from_object", "marker" });
			std::shared_ptr<Calibration> result = std::make_shared<Calibration>();
			Calibration& c = *result;
			c.m_sha256 = digest;
			c.m_revision = integer(doc, "revision", path);
			c.m_camera = text(doc, "camera", path);
			require(0 != c.m_revision && cfg.m_calibration == c.m_revision, "calibration.revision");
			require(cfg.m_camera == c.m_camera, "calibration.camera");
			require("table" == text(doc, "frame", path), "calibration.frame");
			require("integer, top left (0,0), x right, y down" == text(doc, "pixel_centers", path), "calibration.pixel_centers");
			require("P6 RGB8" == text(doc, "color", path), "calibration.color");
			require("P5 uint16 big-endian, zero invalid" == text(doc, "depth", path), "calibration.depth");
			require("registered to color, no distortion" == text(doc, "alignment", path), "calibration.alignment");
			const Value& size = array(doc, "size_px", path);
			require(2 == size.Size() && size[0].IsUint() && size[1].IsUint(), "calibration.size_px");
			c.m_width = size[0].GetUint();
			c.m_height = size[1].GetUint();
			require(0 < c.m_width && c.m_width <= 4096 && 0 < c.m_height && c.m_height <= 4096, "calibration.size_px");
			c.m_depth_scale = number(doc, "depth_scale_m", path);
			require(0.001 == c.m_depth_scale, "calibration.depth_scale_m");
			c.m_fx = number(doc, "fx", path);
			c.m_fy = number(doc, "fy", path);
			c.m_cx = number(doc, "cx", path);
			c.m_cy = number(doc, "cy", path);
			require(c.m_fx > 0, "calibration.fx");
			require(c.m_fy > 0, "calibration.fy");
			require(c.m_cx >= 0 && c.m_cx < c.m_width, "calibration.cx");
			require(c.m_cy >= 0 && c.m_cy < c.m_height, "calibration.cy");
			c.m_table_from_camera = pose(doc, "table_from_camera", "table", c.m_revision);
			c.m_marker_from_object = pose(doc, "marker_from_object", "marker", c.m_revision);
			const Value& marker = field(doc, "marker", path);
			path += ".marker";
			fields(marker, path, { "axes", "side_m", "white_is_one", "rows_top_down" });
			require("x right, y up, z out of face, origin at center" == text(marker, "axes", path), path + ".axes");
			require(flag(marker, "white_is_one", path), path + ".white_is_one");
			c.m_marker_side = number(marker, "side_m", path);
			require(c.m_marker_side > 0, path + ".side_m");
			const Value& rows = array(marker, "rows_top_down", path);
			require(6 == rows.Size(), path + ".rows_top_down");
			for (const auto& row : rows.GetArray())
			{
				require(row.IsString() && 6 == row.GetStringLength(), path + ".rows_top_down");
				const std::string& bits = c.m_marker.emplace_back(json::text(row));
				require(std::string::npos == bits.find_first_not_of("01"), path + ".rows_top_down");
			}
			return result;
		}

		_TyBytes pixels(const fs::path& root, const std::string& name, const Calibration& c, bool color, const std::string& digest, const std::string& path)
		{
			std::string extension = color ? ".ppm" : ".pgm";
			require(name.size() > extension.size() && name.size() <= 96 && name.ends_with(extension) && name.find('.') == name.size() - extension.size() && std::string::npos == name.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-."), path);
			std::string header = (color ? "P6\n" : "P5\n") + std::to_string(c.m_width) + " " + std::to_string(c.m_height) + (color ? "\n255\n" : "\n65535\n");
			size_t size = header.size() + c.m_width * c.m_height * (color ? 3 : 2);
			_TyBytes bytes = read(root / name, size, path);
			if (bytes.size() != size || !std::equal(header.begin(), header.end(), bytes.begin()))
			{
				throw Error("INVALID_PAYLOAD", "Wrong PNM header or pixel count", path);
			}
			verify(bytes, digest, path + "_sha256");
			bytes.erase(bytes.begin(), bytes.begin() + header.size());
			return bytes;
		}
	}

	std::vector<execution::RgbdFrame> loadRecording(const Config& cfg)
	{
		_TyBytes bytes = read(cfg.m_manifest, 1024 * 1024, "$");
		rapidjson::Document doc = parse(std::string(bytes.begin(), bytes.end()));
		fields(doc, "$", { "schema_version", "origin_ms", "calibration_sha256", "frames" });
		require(1 == integer(doc, "schema_version", "$"), "$.schema_version");
		uint64_t origin = integer(doc, "origin_ms", "$");
		std::shared_ptr<const Calibration> c = calibration(cfg, text(doc, "calibration_sha256", "$"));
		const Value& frames = array(doc, "frames", "$");
		require(!frames.Empty() && frames.Size() <= 4096 && frames.Size() <= (64 * 1024 * 1024) / (5 * c->m_width * c->m_height), "$.frames");
		std::vector<RgbdFrame> result;
		result.reserve(frames.Size());
		fs::path root = cfg.m_manifest.parent_path();
		for (const auto& item : frames.GetArray())
		{
			std::string path = "$.frames[" + std::to_string(result.size()) + "]";
			fields(item, path, { "sequence", "sample_ms", "receive_ms", "color", "depth", "color_sha256", "depth_sha256" });
			uint64_t seq = integer(item, "sequence", path);
			uint64_t sample = integer(item, "sample_ms", path);
			uint64_t received = integer(item, "receive_ms", path);
			require(0 != seq && (result.empty() || seq > result.back().m_sequence), path + ".sequence");
			require(sample >= origin && sample <= received, path + ".sample_ms");
			require(cfg.m_start <= INT64_MAX && received - origin <= INT64_MAX - cfg.m_start, path + ".receive_ms");
			sample = cfg.m_start + (sample - origin);
			received = cfg.m_start + (received - origin);
			require(result.empty() || sample > result.back().m_sample, path + ".sample_ms");
			require(result.empty() || received >= result.back().m_received, path + ".receive_ms");
			RgbdFrame& frame = result.emplace_back();
			frame.m_sequence = seq;
			frame.m_sample = sample;
			frame.m_received = received;
			frame.m_calibration = c;
			frame.m_color_sha256 = text(item, "color_sha256", path);
			frame.m_depth_sha256 = text(item, "depth_sha256", path);
			frame.m_rgb = pixels(root, text(item, "color", path), *c, true, frame.m_color_sha256, path + ".color");
			_TyBytes depth = pixels(root, text(item, "depth", path), *c, false, frame.m_depth_sha256, path + ".depth");
			frame.m_depth.reserve(depth.size() / 2);
			for (size_t i = 0; i < depth.size(); i += 2)
			{
				frame.m_depth.push_back(static_cast<uint16_t>((depth[i] << 8) | depth[i + 1]));
			}
		}
		return result;
	}
}

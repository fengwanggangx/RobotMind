#include "probe.h"
#include <iostream>

namespace robotmind::replay
{
	using namespace execution;
	using probe::Bindings;

	namespace
	{
		void check(bool ok, const std::string& test)
		{
			if (!ok)
			{
				throw Error("TEST_FAILED", test);
			}
			std::cout << "PASS " << test << "\n";
		}

		template <typename T>
		void rejects(const Result<T>& result, const std::string& code, const std::string& test)
		{
			check(!result.ok() && code == result.error().m_code, test);
		}

		Reply capture(FileCapture& camera, const Command& cmd)
		{
			Result<Unit> result = camera.start(cmd);
			if (!result.ok())
			{
				throw result.error();
			}
			Reply reply = camera.finish(cmd, camera.wake());
			check("SUCCEEDED" == reply.m_state && cmd.m_identity == reply.m_identity && "NONE" == reply.m_impact && reply.m_still, "capture contract");
			return reply;
		}

		void clockTests(const Config& cfg, const Bindings& ids)
		{
			FileCapture camera(ids.m_camera, ids.m_vision, cfg);
			Command first = ids.capture(1, 1000);
			check(camera.start(first).ok() && 1010 == camera.wake(), "mapped arrival");
			check("RUNNING" == camera.finish(first, 1009).m_state, "no early completion");
			Reply reply = camera.finish(first, 1012);
			check(1012 == reply.m_sample, "reply uses virtual now");
			for (const auto& def : standardDefinitions())
			{
				if (def.getKey() == first.m_operation)
				{
					check(def.validateInput(first.m_args).ok() && def.validateOutput(reply.m_output).ok(), "camera.capture 1.0");
				}
			}
			Command early = ids.observe(reply);
			early.m_at = 1011;
			rejects(camera.consume(ids.m_camera, early, 1012), "FRAME_MISMATCH", "observe before reply");
			Result<RgbdFrame> result = camera.consume(ids.m_camera, ids.observe(reply), 1012);
			check(result.ok(), "consume");
			const RgbdFrame& frame = result.value();
			check(1005 == frame.m_sample && 1010 == frame.m_received && 101 == frame.m_sequence && first.m_identity == frame.m_capture, "exposure and ownership");
			check(320 * 240 * 3 == frame.m_rgb.size() && 320 * 240 == frame.m_depth.size() && 1000 == frame.m_depth[0] && 800 == frame.m_depth[120 * 320 + 120] && 220 == frame.m_rgb[0], "RGB8 and big-endian depth");
			check(320 == frame.m_calibration->m_width && 0.001 == frame.m_calibration->m_depth_scale && 400 == frame.m_calibration->m_fx && 6 == frame.m_calibration->m_marker.size(), "calibration");
			Reply second = capture(camera, ids.capture(3, 1012));
			Result<RgbdFrame> next = camera.consume(ids.m_camera, ids.observe(second), second.m_sample);
			check(next.ok() && 1110 == second.m_sample && 1105 == next.value().m_sample && frame.m_color_sha256 != next.value().m_color_sha256, "preserve sample spacing");
			for (uint64_t age : { 599, 600, 601 })
			{
				FileCapture source(ids.m_camera, ids.m_vision, cfg);
				Reply event = capture(source, first);
				Result<RgbdFrame> read = source.consume(ids.m_camera, ids.observe(event), 1005 + age);
				check(599 == age ? read.ok() : !read.ok() && "FRAME_EXPIRED" == read.error().m_code, "age " + std::to_string(age));
				check(UINT64_MAX == source.wake(), "no retained frame");
			}
			FileCapture backwards(ids.m_camera, ids.m_vision, cfg);
			Reply original = capture(backwards, first);
			rejects(backwards.advance(1009), "CLOCK_ERROR", "clock rollback");
			rejects(backwards.consume(ids.m_camera, ids.observe(original), 1011), "STALE_FRAME", "rollback invalidates cache");
		}

		void bindingTests(const Config& cfg, const Bindings& ids)
		{
			FileCapture camera(ids.m_camera, ids.m_vision, cfg);
			Command first = ids.capture(1, 1000);
			check(camera.start(first).ok(), "first start");
			Command forged = first;
			++forged.m_identity.m_endpoint.m_key.m_generation;
			check("FAILED" == camera.finish(forged, 1010).m_state, "foreign completion");
			Reply reply = camera.finish(first, 1010);
			Command observe = ids.observe(reply);
			rejects(camera.start(ids.capture(3, 1010)), "BUSY", "no overwrite");
			auto mismatch = [&](Command cmd, const std::string& name)
			{
				rejects(camera.consume(ids.m_camera, cmd, 1010), "FRAME_MISMATCH", name);
			};
			Command bad = observe;
			bad.m_identity.m_task = "foreign";
			mismatch(bad, "task");
			bad = observe;
			bad.m_identity.m_step = "s2";
			mismatch(bad, "step");
			bad = observe;
			++bad.m_identity.m_attempt;
			mismatch(bad, "attempt");
			bad = observe;
			bad.m_object = "other";
			mismatch(bad, "object");
			bad = observe;
			bad.m_args[1].m_value.m_value = std::string("other");
			mismatch(bad, "object argument");
			bad = observe;
			std::get<_TyValues>(bad.m_args.front().m_value.m_value).at("sample_time_ms").m_value = int64_t{ 1006 };
			mismatch(bad, "changed sample");
			bad = observe;
			++bad.m_authority;
			mismatch(bad, "authority");
			check(camera.consume(ids.m_camera, observe, 1010).ok(), "only rightful owner");
			rejects(camera.consume(ids.m_camera, observe, 1010), "STALE_FRAME", "single consumption");
			rejects(camera.start(ids.capture(1, 1010)), "INVALID_ARGUMENT", "repeated capture");
			rejects(camera.start(ids.capture(2, 1010)), "INVALID_ARGUMENT", "reused observe id");
			Command second = ids.observe(capture(camera, ids.capture(3, 1010)));
			bad = second;
			bad.m_args.front() = observe.m_args.front();
			rejects(camera.consume(ids.m_camera, bad, 1110), "FRAME_MISMATCH", "swapped frame");
			check(camera.consume(ids.m_camera, second, 1110).ok(), "second frame");
			rejects(camera.start(ids.capture(2, 1110)), "INVALID_ARGUMENT", "out of order");
			for (uint64_t i = 2; i < camera.size(); ++i)
			{
				Reply event = capture(camera, ids.capture(2 * i + 1, 910 + i * 100));
				Result<RgbdFrame> frame = camera.consume(ids.m_camera, ids.observe(event), event.m_sample);
				check(frame.ok() && frame.value().m_sequence == 101 + i, "stream progression");
				if (5 == i)
				{
					check(0 == frame.value().m_depth[120 * 320 + 120], "invalid depth preserved");
				}
			}
			rejects(camera.start(ids.capture(17, 1710)), "END_OF_RECORDING", "no looping");
		}

		void lifecycleTests(const Config& cfg, const Bindings& ids)
		{
			FileCapture camera(ids.m_camera, ids.m_vision, cfg);
			Command first = ids.capture(1, 1000);
			check(camera.start(first).ok(), "in flight");
			camera.reset();
			check(UINT64_MAX == camera.wake() && "FAILED" == camera.finish(first, 1010).m_state, "cancel and late completion");
			Reply reply = capture(camera, ids.capture(3, 1010));
			Command observe = ids.observe(reply);
			auto stale = [&](const InstanceHandle& handle, const std::string& name)
			{
				rejects(camera.consume(handle, observe, 1110), "ENDPOINT_MISMATCH", name);
			};
			InstanceHandle wrong = ids.m_camera;
			++wrong.m_key.m_generation;
			stale(wrong, "capture generation");
			wrong = ids.m_camera;
			++wrong.m_scope.m_session;
			stale(wrong, "session");
			wrong = ids.m_camera;
			++wrong.m_scope.m_epoch;
			stale(wrong, "epoch");
			wrong = ids.m_camera;
			wrong.m_key.m_body_id.m_value = "robot_c";
			stale(wrong, "body");
			wrong = ids.m_camera;
			wrong.m_key.m_provider_id = "other";
			stale(wrong, "provider");
			Command old = observe;
			++old.m_identity.m_endpoint.m_key.m_generation;
			rejects(camera.consume(ids.m_camera, old, 1110), "ENDPOINT_MISMATCH", "recognizer generation");
			camera.revoke();
			rejects(camera.consume(ids.m_camera, observe, 1110), "REVOKED", "revoke cached frame");
			rejects(camera.start(ids.capture(5, 1110)), "REVOKED", "no implicit reactivation");

			FileCapture cancelled(ids.m_camera, ids.m_vision, cfg);
			Command pending = ids.observe(capture(cancelled, first));
			cancelled.reset();
			rejects(cancelled.consume(ids.m_camera, pending, 1010), "STALE_FRAME", "cancel cached frame");
			pending = ids.observe(capture(cancelled, ids.capture(3, 1010)));
			pending.m_deadline = 1120;
			rejects(cancelled.consume(ids.m_camera, pending, 1120), "OBSERVE_TIMEOUT", "observe deadline");
			rejects(cancelled.consume(ids.m_camera, pending, 1121), "STALE_FRAME", "observe timeout releases frame");
			Command last = ids.capture(5, 1121);
			check(cancelled.start(last).ok(), "start before revoke");
			cancelled.revoke();
			check("FAILED" == cancelled.finish(last, 1210).m_state && UINT64_MAX == cancelled.wake(), "revoke in flight");

			for (Fault fault : { Fault::Reject, Fault::Delay, Fault::Drop, Fault::Disconnect, Fault::Corrupt })
			{
				Config injected = cfg;
				injected.m_injection.emplace(101, fault, Fault::Delay == fault ? 37 : 0);
				FileCapture source(ids.m_camera, ids.m_vision, injected);
				Result<Unit> started = source.start(first);
				if (Fault::Reject == fault)
				{
					rejects(started, "LOCAL_REJECTION", "injected refusal");
					continue;
				}
				check(started.ok(), "fault accepted");
				uint64_t at = source.wake();
				Reply event = source.finish(first, at);
				if (Fault::Delay == fault)
				{
					Result<RgbdFrame> delayed = source.consume(ids.m_camera, ids.observe(event), at);
					check(delayed.ok() && 1047 == at && 1005 == delayed.value().m_sample && at == delayed.value().m_received, "delay does not refresh exposure");
					continue;
				}
				std::string code = Fault::Disconnect == fault ? "DEVICE_LOST" : Fault::Drop == fault ? "CAPTURE_TIMEOUT"
				                                                                                     : "INVALID_PAYLOAD";
				check("FAILED" == event.m_state && event.m_output.empty() && source.error().has_value() && code == source.error()->m_code && UINT64_MAX == source.wake(), code);
				if (Fault::Drop == fault)
				{
					check(at == first.m_deadline && "FAILED" == source.finish(first, at + 1).m_state, "timeout cannot turn into success");
				}
			}
		}
	}
}

int main(int argc, char** argv)
{
	using namespace robotmind::replay;
	if (3 != argc)
	{
		return 2;
	}
	try
	{
		Config cfg{ argv[1], "camera_front", 1, 1000 };
		Bindings ids;
		std::string name = argv[2];
		if ("v02_04" == name)
		{
			clockTests(cfg, ids);
		}
		else if ("v02_06" == name)
		{
			bindingTests(cfg, ids);
		}
		else if ("v02_08" == name)
		{
			lifecycleTests(cfg, ids);
		}
		else
		{
			return 2;
		}
		return 0;
	}
	catch (const robotmind::Error& err)
	{
		std::cerr << err.m_code << " " << err.m_path << " " << err.m_message << "\n";
		return 1;
	}
}

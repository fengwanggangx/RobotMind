#pragma once
#include <robotmind/adapters/replay.h>

namespace robotmind::probe
{
	// Standalone W2 contract probe. These identities never enter a TaskManager.
	struct Bindings
	{
		RegistryScope m_scope{ 1, BodyId{ "robot_d" }, 1, "replay-probe" };
		InstanceHandle m_camera{ m_scope, { m_scope.m_body_id, 1, "camera_provider", 1, "capture" } };
		InstanceHandle m_vision{ m_scope, { m_scope.m_body_id, 1, "vision_provider", 2, "observe" } };

		execution::Command capture(uint64_t id, uint64_t now) const
		{
			return { { m_camera, "t1", "s1", "capture", "capture", 1, id }, { "camera.capture" }, { { "format", { std::string("rgbd") }, "" } }, "", "bottle", now, now + 500, 1 };
		}

		execution::Command observe(const execution::Reply& reply) const
		{
			PropertyValue::_TyArray channels{ { std::string("identity") }, { std::string("pose") } };
			return { { m_vision, "t1", "s1", "observe", "observe", 1, reply.m_identity.m_id + 1 }, { "scene.observe" }, { reply.m_output.at(0), { "object_id", { std::string("bottle") }, "" }, { "predicates", { std::move(channels) }, "" } }, "", "bottle", reply.m_sample, reply.m_sample + 800, 1 };
		}
	};
}

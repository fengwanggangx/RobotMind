#include <fstream>
#include <iostream>
#include <robotmind/body/manager.h>
#include <sstream>
#include <stdexcept>
using namespace robotmind;

namespace
{
	void check(bool ok, const std::string& name)
	{
		if (!ok)
		{
			throw std::runtime_error(name);
		}
		std::cout << "PASS " << name << "\n";
	}

	std::string replaceOne(const std::string& input, const std::string& before, const std::string& after)
	{
		std::string result = input;
		size_t pos = result.find(before);
		if (std::string::npos == pos)
		{
			throw std::runtime_error("Fixture mismatch: " + before);
		}
		result.replace(pos, before.size(), after);
		return result;
	}

	void invalid(const std::string& json, const std::string& code, const std::string& name)
	{
		Result<Body> body = BodyLoader::loadFromString(json);
		if (body.ok())
		{
			throw std::runtime_error(name + " unexpectedly accepted");
		}
		check(code == body.error().m_code, name + " " + body.error().m_code + " " + body.error().m_path);
	}

	void testConfig(const std::filesystem::path& dir)
	{
		std::filesystem::path path = dir / "robot_a.json";
		Body a = BodyLoader::loadFromFile(path).value();
		Body c = BodyLoader::loadFromFile(dir / "robot_c.json").value();
		Body d = BodyLoader::loadFromFile(dir / "robot_d.json").value();
		DeviceId arm{ "arm_main" }, jaw{ "gripper_main" };
		NodeId root{ "base_link" }, tool{ "gripper_node" }, base{ "arm_node" }, camera{ "camera_node" };
		Device device = a.getDevice(arm).value();
		const BodyTopology& tree = a.getTopology();
		check(BodyLifecycle::Loaded == a.getState().m_lifecycle && DeviceLifecycle::Created == device.getLifecycle() && !a.isHealthy(), "T01 loaded");
		check(3 == a.getDeviceCount() && 4 == tree.getAllNodes().size(), "T02 assembly");
		check("arm.serial" == device.getType() && "DEVICE_NOT_FOUND" == a.getDevice(DeviceId{ "absent" }).error().m_code, "T03 device");
		check(1 == c.findDevicesByType("gripper.parallel").size(), "T04 type");
		check(3 == c.findDevicesByCategory(DeviceCategory::Mechanism).size(), "T05 category");
		check(6 == device.getProperties().getAs<int64_t>("dof").value() && !device.getProperties().getAs<bool>("dof").ok(), "T06 types");
		check("DEVICE_PROPERTY_NOT_FOUND" == device.getProperty("missing").error().m_code, "T07 missing");
		check(a.getSnapshot().getState().m_revision == a.getState().m_revision, "T08 snapshot");
		check(root == d.getRootNode().m_id && 0 == d.getTopology().getDepth(root).value() && !tree.getParent(root).value().has_value(), "T09 root");
		check(std::vector<NodeId>{ tool } == tree.getChildren(base).value(), "T10 children");
		check(std::vector<NodeId>{ base, root } == tree.getAncestors(tool).value() && tree.isAncestor(root, tool).value(), "T11 ancestors");
		check(3 == c.getDevicesUnder(base).value().size(), "T12 subtree");
		check(std::vector<NodeId>{ tool, base, root, camera } == tree.getPath(tool, camera).value() && std::vector<NodeId>{ root, base, tool } == a.getDevicePath(jaw).value(), "T13 paths");
		check(std::vector<NodeId>{ root } == tree.getPath(root, root).value() && !tree.getParent(NodeId{ "none" }).ok(), "path edge cases");
		std::ifstream file(path);
		std::ostringstream content;
		content << file.rdbuf();
		std::string json = content.str();
		invalid(replaceOne(json, "\"parent\": \"arm_node\"", "\"parent\": \"gripper_node\""), "BODY_TOPOLOGY_CYCLE", "T14");
		std::string orphan = json.substr(0, json.rfind(',', json.rfind("\"parent\"")));
		orphan = json.substr(0, json.rfind(',', json.rfind('{', json.rfind("\"parent\"")))) + "]}";
		invalid(orphan, "BODY_ORPHAN_NODE", "T15");
		invalid(replaceOne(json, "\"device_id\": \"arm_main\"", "\"device_id\": \"absent\""), "DEVICE_NOT_FOUND", "T16");
		invalid(replaceOne(json, "\"id\": \"arm_main\"", "\"id\": \"camera_front\""), "DEVICE_DUPLICATE_ID", "T17");
		invalid(replaceOne(json, "\"rotation_xyzw\": [", "\"rotation_xyzw\": [1,"), "BODY_INVALID_TRANSFORM", "bad vector length");
		size_t q = json.find('[', json.find("rotation_xyzw"));
		std::string zero = json;
		zero.replace(q, json.find(']', q) - q + 1, "[0,0,0,0]");
		invalid(zero, "BODY_INVALID_TRANSFORM", "T28 quaternion");
		invalid(replaceOne(json, "\"dof\": 6", "\"dof\": 0"), "DEVICE_INVALID_PROPERTY", "dof");
		invalid(replaceOne(json, "\"max_opening_m\": 0.1", "\"max_opening_m\": 0.01"), "DEVICE_INVALID_LIMIT", "min max");
		invalid(replaceOne(json, "\"dof\": 6", "\"dof\": 6, \"dof\": 2"), "BODY_CONFIG_INVALID", "duplicate key");
		invalid(replaceOne(json, "\"dof\": 6", "\"dof\": [null]"), "BODY_CONFIG_INVALID", "nested null");
		invalid(replaceOne(json, "\"required\": true", "\"required\": 1"), "BODY_CONFIG_INVALID", "boolean");
		invalid(replaceOne(json, "\"kind\": \"structure\"", "\"kind\": \"wrong\""), "BODY_CONFIG_INVALID", "kind");
		invalid(replaceOne(json, "\"category\": \"sensor\"", "\"category\": \"wrong\""), "DEVICE_INVALID_CATEGORY", "category");
		invalid(replaceOne(json, "\"1.0\"", "\"3.0\""), "BODY_SCHEMA_UNSUPPORTED", "schema version");
		invalid(replaceOne(json, "\"root_node\":", "\"bad\": 0,\"root_node\":"), "BODY_CONFIG_INVALID", "unknown field");
		invalid("{bad", "BODY_CONFIG_INVALID", "syntax");
		Body custom = BodyLoader::loadFromFile(dir / "robot_custom.json").value();
		check(2 == custom.getDevices().front().getProperties().getAs<int64_t>("channels").value(), "T26 custom");
	}

	StateUpdate event(const Body& body, const std::string& id, uint64_t seq)
	{
		StateUpdate update;
		update.m_ref = { body.getId(), body.getEpoch(), DeviceId{ id } };
		update.m_source = "simulator";
		update.m_seq = seq;
		update.m_sample_time = seq;
		return update;
	}

	void testRuntime(const std::filesystem::path& dir)
	{
		BodyManager manager;
		BodyId a = manager.loadBody(dir / "robot_a.json").value();
		BodyId b = manager.loadBody(dir / "robot_b.json").value();
		BodyId d = manager.loadBody(dir / "robot_d.json").value();
		check(!manager.loadBody(dir / "robot_a.json").ok() && !manager.hasActiveBody(), "duplicate registration");
		Body first = manager.activateBody(d).value();
		check(first.isHealthy() && first.isActive() && 1 == first.getState().m_ready_count, "T18 simulator");
		StateUpdate ev = event(first, "camera_front", 1);
		ev.m_health = Health::Fault;
		ev.m_diagnostic = Diagnostic{ "lost", "error", "", "lost", "failure", 0 };
		check(manager.applyStateUpdate(ev).ok(), "fault injection");
		Body failed = manager.getActiveSnapshot().value();
		check(1 == failed.getState().m_fault_count && 1 == failed.getState().m_diagnostics.size() && 2 == failed.getState().m_revision, "T19 aggregate");
		check(Health::Fault == failed.getState().m_health && failed.hasRequiredDeviceFault(), "T21 required");
		Body old = manager.switchBody(a).value();
		StateUpdate camera = event(old, "camera_front", 1);
		camera.m_health = Health::Fault;
		check(manager.applyStateUpdate(camera).ok() && Health::Degraded == manager.getActiveBody().value().getState().m_health, "T20 optional");
		check(!manager.applyStateUpdate(camera).ok() && 2 == manager.getActiveBody().value().getState().m_revision, "T28 duplicate");
		Body second = manager.switchBody(b).value();
		Body current = manager.switchBody(a).value();
		check(old.getEpoch() < second.getEpoch() && second.getEpoch() < current.getEpoch(), "T22 epochs");
		check(!manager.loadBody(dir / "missing.json").ok() && !manager.switchBody(BodyId{ "missing" }).ok() && current.getEpoch() == manager.getActiveBody().value().getEpoch(), "T23 rollback");
		check("BODY_STALE_EPOCH" == manager.applyStateUpdate(camera).error().m_code && 1 == manager.getActiveBody().value().getState().m_revision, "T24 stale");
		check(first.isHealthy() && first.isActive() && 1 == first.getState().m_revision && !first.hasFault(), "T25 historical snapshot");
		uint64_t seq = 1;
		for (Activity activity : { Activity::Busy, Activity::Stopping, Activity::Unknown })
		{
			StateUpdate update = event(current, "arm_main", seq++);
			update.m_activity = activity;
			check(manager.applyStateUpdate(update).ok() && "BODY_BUSY" == manager.switchBody(b).error().m_code, "T27 idle required");
		}
		StateUpdate recovery = event(current, "arm_main", seq++);
		recovery.m_lifecycle = DeviceLifecycle::Offline;
		check(manager.applyStateUpdate(recovery).ok() && manager.getActiveBody().value().hasRequiredDeviceFault(), "disconnect");
		recovery.m_seq = seq++;
		recovery.m_lifecycle = DeviceLifecycle::Ready;
		check(!manager.applyStateUpdate(recovery).ok(), "no direct ready");
		recovery.m_lifecycle = DeviceLifecycle::Initializing;
		check(manager.applyStateUpdate(recovery).ok(), "initializing");
		recovery.m_seq = seq++;
		recovery.m_lifecycle = DeviceLifecycle::Ready;
		recovery.m_health = Health::Healthy;
		recovery.m_activity = Activity::Idle;
		check(manager.applyStateUpdate(recovery).ok() && manager.getActiveBody().value().isHealthy(), "fresh self test");
		StateUpdate sample = event(current, "arm_main", seq++);
		sample.m_heartbeat = true;
		sample.m_telemetry = PropertySet({ { "temperature_c", PropertyValue{ 35.5 } } });
		sample.m_diagnostic = Diagnostic{ "warm", "warning", "", "TEMP", "warm", 0 };
		check(manager.applyStateUpdate(sample).ok(), "telemetry update");
		Device arm = manager.getActiveSnapshot().value().getDevice(DeviceId{ "arm_main" }).value();
		check(35.5 == std::get<double>(arm.getTelemetry("temperature_c").value().m_value) && sample.m_sample_time == arm.getState().m_last_heartbeat, "sample and heartbeat");
		StateUpdate clear = event(current, "arm_main", seq++);
		clear.m_clear_diagnostic = "warm";
		clear.m_sample_time = 0;
		check(!manager.applyStateUpdate(clear).ok(), "timestamp rollback");
		clear.m_sample_time = seq;
		clear.m_source = "foreign";
		check(!manager.applyStateUpdate(clear).ok(), "unknown source");
		clear.m_source = "simulator";
		check(manager.applyStateUpdate(clear).ok() && manager.getActiveSnapshot().value().getState().m_diagnostics.empty(), "clear diagnostic");
		check(!manager.unloadBody(a).ok() && manager.deactivateBody().ok() && !manager.applyStateUpdate(recovery).ok() && manager.unloadBody(a).ok(), "deactivate and unload");
	}
}

int main(int argc, char** argv)
{
	if (2 != argc)
	{
		return 2;
	}
	try
	{
		testConfig(argv[1]);
		testRuntime(argv[1]);
	}
	catch (const std::exception& e)
	{
		std::cerr << "FAIL " << e.what() << "\n";
		return 1;
	}
	return 0;
}

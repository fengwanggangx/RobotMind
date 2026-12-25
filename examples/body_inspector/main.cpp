#include <iostream>
#include <robotmind/body/manager.h>
using namespace robotmind;

int main(int argc, char** argv)
{
	if (argc < 2 || argc > 3 || (3 == argc && "--simulate" != std::string_view(argv[2])))
	{
		std::cerr << "Usage: BodyInspector <body.json> [--simulate]\n";
		return 2;
	}
	BodyManager manager;
	Result<Body> loaded = BodyLoader::loadFromFile(argv[1]);
	if (!loaded.ok())
	{
		const Error& e = loaded.error();
		std::cerr << e.m_code << " " << e.m_path << " " << e.m_related_id << " " << e.m_message << " " << e.m_details << "\n";
		return 1;
	}
	Body body = std::move(loaded).value();
	if (3 == argc)
	{
		Result<BodyId> id = manager.registerBody(std::move(body));
		if (!id.ok())
		{
			return 1;
		}
		Result<Body> active = manager.activateBody(id.value());
		if (!active.ok())
		{
			return 1;
		}
		body = std::move(active).value();
	}
	std::cout << body.getId().m_value << "  " << body.getName() << "  revision " << body.getRevision() << "  epoch " << body.getEpoch() << (body.isActive() ? " ACTIVE" : " LOADED") << (body.isHealthy() ? " HEALTHY" : " UNKNOWN") << "\n";
	const BodyTopology& tree = body.getTopology();
	std::vector<BodyNode> nodes = tree.getAllNodes();
	for (const auto& node : nodes)
	{
		std::cout << std::string(tree.getDepth(node.m_id).value() * 2, ' ') << node.m_id.m_value;
		if (node.m_device_id.has_value())
		{
			Device device = body.getDevice(*node.m_device_id).value();
			std::cout << " [" << device.getId().m_value << "] " << device.getType() << (device.isReady() ? " READY HEALTHY IDLE" : " CREATED UNKNOWN");
		}
		std::cout << "\n";
	}
	std::cout << "Devices " << body.getDeviceCount() << "  Nodes " << nodes.size() << "  Mounts " << nodes.size() - 1 << "\n";
	return 0;
}

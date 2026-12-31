#include <robotmind/capability/assembler.h>

#include <robotmind/provider/declared.h>
namespace robotmind
{
	AssemblyInput simulationInput()
	{
		AssemblyInput input;
		input.m_factory = declaredProvider;
		input.m_definitions = standardDefinitions();
		input.m_services.emplace("sim_vision", ServiceSnapshot{ { "vision.infer" }, true, 1, 0 });
		auto device = [&input](const std::string& type, const std::string& role, const std::string& deviceType)
		{
			ProviderDescriptor& desc = input.m_types[type];
			desc.m_type = type;
			desc.m_version = "1.0.0";
			desc.m_devices[role].m_types.insert(deviceType);
		};
		device("sim.rgbd", "camera", "camera.rgbd");
		device("sim.serial_arm", "arm", "arm.serial");
		device("sim.parallel_jaw", "jaw", "gripper.parallel");
		device("sim.vacuum", "cup", "gripper.vacuum");
		ProviderDescriptor& vision = input.m_types["sim.vision"];
		vision.m_type = "sim.vision";
		vision.m_version = "1.0.0";
		vision.m_services.emplace("vision", DefinitionKey{ "vision.infer" });
		for (const auto& def : input.m_definitions)
		{
			const std::string& name = def.getKey().m_name;
			size_t dot = name.find('.');
			std::string group = name.substr(0, dot);
			std::string role = "scene" == group ? "vision" : "vacuum" == group ? "cup"
			                                                                   : group;
			for (auto& [type, desc] : input.m_types)
			{
				if (!container::with(desc.m_devices, role) && !container::with(desc.m_services, role))
				{
					continue;
				}
				ExportSpec& offer = desc.m_exports.emplace_back();
				offer.m_id = name.substr(dot + 1);
				offer.m_definition = def.getKey();
				offer.m_roles.insert(role);
				offer.m_resources = def.getResourceRoles();
				for (const auto& spec : def.getLimits())
				{
					LimitSource& source = offer.m_limits[spec.m_key];
					source.m_role = role;
					if ("opening_m" == spec.m_key)
					{
						source.m_min_field = "min_opening_m";
						source.m_max_field = "max_opening_m";
					}
					else
					{
						source.m_max_field = "speed_m_s" == spec.m_key ? "max_speed_m_s" : "max_payload_kg";
					}
				}
			}
		}
		return input;
	}
}

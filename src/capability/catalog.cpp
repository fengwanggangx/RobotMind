#include <limits>
#include <robotmind/capability/definition.h>

namespace robotmind
{
	namespace
	{
		ParameterSpec field(const std::string& name, FieldType t = FieldType::String)
		{
			ParameterSpec spec;
			spec.m_name = name;
			spec.m_type = t;
			return spec;
		}

		ParameterSpec number(const std::string& name, const std::string& unit, double low = 0)
		{
			ParameterSpec spec = field(name, FieldType::Number);
			spec.m_unit = unit;
			spec.m_min = low;
			return spec;
		}

		ParameterSpec flag(const std::string& name, std::optional<bool> expected = {})
		{
			ParameterSpec spec = field(name, FieldType::Boolean);
			spec.m_expected = expected;
			return spec;
		}

		ParameterSpec choices(const std::string& name, std::set<std::string> values)
		{
			ParameterSpec spec = field(name);
			spec.m_choices = std::move(values);
			return spec;
		}
	}

	std::vector<CapabilityDefinition> standardDefinitions()
	{
		std::vector<CapabilityDefinition> out;
		ExecutionTraits read;
		ExecutionTraits motion{ Effect::Motion, false };
		ExecutionTraits change{ Effect::StateChange, false };
		LimitSpec payload{ "rated_payload_kg", "kg", "" };
		LimitSpec opening{ "opening_m", "m", "target_opening_m" };
		ParameterSpec target = number("target_opening_m", "m");
		ParameterSpec actual = number("actual_opening_m", "m");
		ParameterSpec contact = flag("contact");
		out.emplace_back(DefinitionSpec{ { "camera.capture" }, "Timestamped calibrated frame", "No recognition", { choices("format", { "rgbd" }) }, { field("frame", FieldType::Frame) }, {}, { { "camera", Access::Read } }, read });
		out.emplace_back(DefinitionSpec{ { "scene.observe" }, "Observation candidates or unknown reasons", "No world writes", { field("frame", FieldType::Frame), field("object_id"), field("predicates", FieldType::Names) }, { field("observations", FieldType::Observations), field("unknown_reasons", FieldType::Names) }, {}, { { "vision", Access::Read } }, read });
		out.emplace_back(DefinitionSpec{ { "arm.move" }, "Reached pose with feedback", "No grasp proof", { field("target", FieldType::Pose), number("speed_m_s", "m/s", std::numeric_limits<double>::denorm_min()), field("tcp_id") }, { field("actual_pose", FieldType::Pose), flag("reached", true) }, { { "speed_m_s", "m/s", "speed_m_s" }, payload }, { { "arm", Access::Exclusive }, { "workspace", Access::Exclusive } }, motion });
		out.emplace_back(DefinitionSpec{ { "arm.hold" }, "Controller hold confirmed", "No object possession proof", { field("control_context") }, { flag("holding_mode_confirmed", true) }, {}, { { "arm", Access::Exclusive } }, change });
		out.emplace_back(DefinitionSpec{ { "jaw.open" }, "Reached opening", "No placement proof", { target }, { actual, contact, flag("reached", true) }, { opening }, { { "jaw", Access::Exclusive } }, motion });
		out.emplace_back(DefinitionSpec{ { "jaw.close" }, "Reached target or contact stop", "No grasp proof", { target }, { actual, contact, choices("stop_reason", { "TARGET", "CONTACT" }) }, { opening, payload }, { { "jaw", Access::Exclusive } }, motion });
		out.emplace_back(DefinitionSpec{ { "vacuum.on" }, "Circuit enabled", "No grasp proof", { field("profile_id") }, { flag("enabled", true), choices("pressure_status", { "STABLE", "UNSTABLE" }) }, { payload }, { { "cup", Access::Exclusive } }, change });
		out.emplace_back(DefinitionSpec{ { "vacuum.off" }, "Circuit disabled", "No release proof", { field("profile_id") }, { flag("enabled", false), choices("pressure_status", { "RELEASED", "RESIDUAL" }) }, {}, { { "cup", Access::Exclusive } }, change });
		return out;
	}
}

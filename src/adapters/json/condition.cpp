#include "worldJson.h"

namespace robotmind::world
{
	using namespace input;
	namespace
	{
		const _TyNames kinds{ "Object", "Body", "Tool", "Zone", "Surface" };
		const std::map<std::string, std::vector<std::string>> signatures{
			{ "Stable", { "Object", "Zone" } }, { "At", { "Object", "Zone" } }, { "SupportedBy", { "Object", "Surface" } }, { "Holding", { "Body", "Object" } }, { "CarryFree", { "Body" } }, { "Ready", { "Body" } }, { "IdentityConsistent", { "Object" } }, { "Located", { "Object" } }, { "Graspable", { "Object" } }, { "Suctionable", { "Object" } }, { "PlacementAllowed", { "Zone" } }, { "Mass", { "Object" } }, { "Width", { "Object" } }
		};

		struct Compiler
		{
			std::map<std::string, std::string> m_parameters;
			size_t m_count{};

			EntityRef argument(const Value& value, const std::string& path, const std::string& expected, bool allowZone) const
			{
				require(value.IsObject() && 1 == value.MemberCount(), path);
				EntityRef arg;
				std::string kind;
				if (value.HasMember("var"))
				{
					arg = { "var", text(value, "var", path) };
					require(container::try_vfind(m_parameters, arg.m_id, kind), path);
				}
				else
				{
					const Value& entity = field(value, "entity", path);
					fields(entity, path, { "kind", "id" });
					kind = text(entity, "kind", path);
					arg = { kind, text(entity, "id", path) };
				}
				require(kind == expected || (allowZone && "Zone" == kind), path);
				return arg;
			}

			Condition node(const Value& value, const std::string& path, size_t depth, bool numeric)
			{
				if (depth > 32 || ++m_count > 1024)
				{
					throw Error("EXPRESSION_LIMIT", "Condition too large", path);
				}
				require(value.IsObject(), path);
				Condition out;
				out.m_path = path;
				if (numeric && value.HasMember("value"))
				{
					fields(value, path, { "value", "unit" });
					out.m_op = "value";
					out.m_number = number(value, "value", path);
					out.m_unit = text(value, "unit", path);
					require("kg" == out.m_unit || "m" == out.m_unit, path);
				}
				else if (numeric || value.HasMember("pred"))
				{
					const char* name = numeric ? "attr" : "pred";
					fields(value, path, { name, "args" });
					out.m_op = text(value, name, path);
					const auto mIter = signatures.find(out.m_op);
					require(signatures.end() != mIter && numeric == ("Mass" == out.m_op || "Width" == out.m_op), path + "." + name);
					if (numeric)
					{
						out.m_unit = "Mass" == out.m_op ? "kg" : "m";
					}
					const Value& args = array(value, "args", path);
					require(args.Size() == mIter->second.size(), path + ".args");
					size_t index = 0;
					for (const auto& item : args.GetArray())
					{
						out.m_args.push_back(argument(item, path + ".args[" + std::to_string(index) + "]", mIter->second[index], "SupportedBy" == out.m_op && 1 == index));
						++index;
					}
				}
				else if (value.HasMember("cmp"))
				{
					fields(value, path, { "cmp", "left", "right" });
					static const _TyNames ops{ "eq", "ne", "lt", "le", "gt", "ge" };
					out.m_op = text(value, "cmp", path);
					require(container::with(ops, out.m_op), path + ".cmp");
					for (const char* side : { "left", "right" })
					{
						out.m_children.push_back(node(field(value, side, path), path + "." + side, depth + 1, true));
					}
					require(out.m_children.front().m_unit == out.m_children.back().m_unit, path + ".right");
				}
				else
				{
					require(1 == value.MemberCount(), path);
					out.m_op = json::text(value.MemberBegin()->name);
					const Value& arg = value.MemberBegin()->value;
					if ("not" == out.m_op)
					{
						out.m_children.push_back(node(arg, path + ".not", depth + 1, false));
					}
					else
					{
						require(("all" == out.m_op || "any" == out.m_op) && arg.IsArray() && !arg.Empty(), path);
						for (const auto& child : arg.GetArray())
						{
							out.m_children.push_back(node(child, path + "." + out.m_op + "[" + std::to_string(out.m_children.size()) + "]", depth + 1, false));
						}
					}
				}
				return out;
			}
		};
	}

	Result<Condition> compile(const std::string& json)
	{
		try
		{
			rapidjson::Document doc = parse(json);
			fields(doc, "$", { "parameters", "condition" });
			const Value& params = field(doc, "parameters", "$");
			require(params.IsObject(), "$.parameters");
			Compiler compiler;
			for (const auto& param : params.GetObject())
			{
				std::string name = json::text(param.name);
				std::string kind = text(params, name.c_str(), "$.parameters");
				require(!name.empty() && container::with(kinds, kind), "$.parameters." + name);
				compiler.m_parameters.emplace(name, kind);
			}
			Condition out = compiler.node(field(doc, "condition", "$"), "$.condition", 1, false);
			out.m_parameters = std::move(compiler.m_parameters);
			return out;
		}
		catch (const Error& err)
		{
			return err;
		}
	}
}

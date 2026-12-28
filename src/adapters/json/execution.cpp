#include "worldJson.h"
#include <robotmind/execution/runtime.h>

namespace robotmind::execution
{
	Result<Config> parseConfig(const std::string& json)
	{
		using namespace world::input;
		try
		{
			rapidjson::Document doc = parse(json);
			fields(doc, "$", { "schema_version", "revision", "task_timeout_ms", "resource_wait_ms", "observation_ttl_ms", "verification_ms", "stop_ack_ms", "lease_ttl_ms", "renew_every_ms", "refresh_every_ms", "extra_observations", "extra_attempts" });
			require(1 == integer(doc, "schema_version", "$"), "schema_version");
			Config cfg{ integer(doc, "revision", "$"), integer(doc, "task_timeout_ms", "$"), integer(doc, "resource_wait_ms", "$"), integer(doc, "observation_ttl_ms", "$"), integer(doc, "verification_ms", "$"), integer(doc, "stop_ack_ms", "$"), integer(doc, "lease_ttl_ms", "$"), integer(doc, "renew_every_ms", "$"), integer(doc, "refresh_every_ms", "$"), integer(doc, "extra_observations", "$"), integer(doc, "extra_attempts", "$") };
			require(cfg.valid(), "execution");
			return cfg;
		}
		catch (const Error& err)
		{
			return err;
		}
	}
}

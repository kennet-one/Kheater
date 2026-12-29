#pragma once
#include <stdbool.h>
#include <stdint.h>

/* The event task can timestamp a disconnect after the watchdog read now. */
static inline uint32_t mesh_outage_age(uint32_t now, uint32_t since)
{
	uint32_t elapsed = now - since;
	return since && elapsed <= INT32_MAX ? elapsed : 0;
}

/* A parent without a root ACK is still an outage. A failed mesh restart
 * must not reset its age or make the next five-second tick retry it. */
static inline bool mesh_restart_due(uint32_t now, uint32_t down_since,
                                    uint32_t last_attempt, bool ota_active)
{
	return !ota_active && mesh_outage_age(now, down_since) >= 75000U &&
		(!last_attempt || now - last_attempt >= 20000U);
}

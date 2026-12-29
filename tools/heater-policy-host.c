#include "../main/heater_policy.h"
#include "../main/mesh_recovery_policy.h"
#include <assert.h>
#include <stdio.h>

int main(void)
{
    assert(!mesh_restart_due(80000, 0, 0, false));
    assert(!mesh_restart_due(80000, 80001, 0, false));
    assert(mesh_outage_age(80000, 80001) == 0);
    assert(!mesh_restart_due(75999, 1000, 0, false));
    assert(mesh_restart_due(76000, 1000, 0, false));
    assert(!mesh_restart_due(76000, 1000, 0, true));
    assert(!mesh_restart_due(81000, 1000, 76000, false));
    assert(mesh_restart_due(96000, 1000, 76000, false));
    assert(mesh_restart_due(50000, UINT32_MAX-30000, 20000, false));
    puts("Mesh outage, restart backoff, OTA guard and timer wrap passed");
    if (!heater_policy_self_test()) {
        fputs("Heater relay policy selftest failed\n", stderr);
        return 1;
    }
    puts("Heater relay policy selftest passed (no hardware)");
    return 0;
}

#include "../main/heater_policy.h"
#include "../main/mesh_recovery_policy.h"
#include <assert.h>
#include <stdio.h>

int main(void)
{
    heater_policy_outputs_t off = {0};
    heater_policy_outputs_t stage = heater_policy_auto_protected(
        26.3f, 26.1f, .5f, .2f, off, 30000, 0, 30000, true);
    assert(stage.fan && stage.heat_low && !stage.heat_high);
    stage = heater_policy_auto_protected(26.3f, 25.6f, .5f, .2f, stage, 60000, 30000, 30000, true);
    assert(stage.heat_low && !stage.heat_high);
    stage = heater_policy_auto_protected(26.3f, 25, .5f, .2f, off, 100, 0, 30000, true);
    assert(stage.fan && !stage.heat_low && !stage.heat_high);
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

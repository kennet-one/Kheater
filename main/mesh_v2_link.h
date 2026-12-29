#pragma once

#include <stddef.h>

#include "esp_err.h"
#include "keemash_mesh_node.h"

esp_err_t mesh_v2_link_require(void);
void mesh_v2_link_log_diagnostics(void);
bool mesh_io_enter(void);
void mesh_io_leave(void);
bool mesh_io_pause(void);
void mesh_io_resume(void);

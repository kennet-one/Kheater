#include <inttypes.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_app_desc.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_mesh.h"
#include "esp_netif.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "nvs_flash.h"

#include "keemash_log_time_vprintf.h"
#include "keemash_mesh_network.h"
#include "keemash_mesh_node.h"
#include "keemash_mesh_ota_receiver.h"
#include "heater_controller.h"
#include "heater_i2c.h"
#include "heater_climate.h"
#include "heater_display.h"
#include "heater_output.h"
#include "heater_schedule.h"
#include "heater_status_publisher.h"
#include "legacy_proto.h"
#include "mesh_log_stream.h"
#include "mesh_proto.h"
#include "mesh_time_sync.h"
#include "mesh_v2_link.h"
#include "mesh_recovery_policy.h"

#define RX_SIZE 512
#define MESH_BOOT_RETRY_MS 10000U
#define ROLLBACK_HEALTH_MS 20000U
#define RECOVERY_CHECK_MS 5000U
#define ACK_FRESH_MS 30000U
#define RECOVERY_BURST_MS 5000U
#define RECOVERY_RECONNECT_MS 30000U
#define RECOVERY_LOG_MS 15000U
#define RECOVERY_ACTION_BACKOFF_MS 20000U

#ifdef CONFIG_KHEATER_MESH_RELAY_ELIGIBLE
#define KHEATER_RELAY_ELIGIBLE true
#else
#define KHEATER_RELAY_ELIGIBLE false
#endif

typedef enum {
	RECOVERY_OK = 0,
	RECOVERY_WAIT_ACK = 1,
	RECOVERY_RECONNECT = 2,
	RECOVERY_MESH_RESTART = 3,
} recovery_phase_t;

static const char *TAG = "Kheater";
static const uint8_t MESH_ID[6] = {0x77, 0x77, 0x77, 0x77, 0x77, 0x77};

static volatile bool s_running = true;
static volatile bool s_parent_connected;
static volatile bool s_mesh_recovering;
static esp_netif_t *s_netif_sta;
static mesh_addr_t s_parent_addr;
static mesh_addr_t s_root_mesh_addr;
static int s_layer = -1;
static uint32_t s_unhealthy_since_ms;
static uint32_t s_last_burst_ms;
static uint32_t s_last_recovery_log_ms;
static uint32_t s_last_recovery_action_ms;
static uint32_t s_last_soft_reconnect_ms;
static uint32_t s_boot_seq;
static uint16_t s_parent_disconnect_count;
static uint16_t s_no_parent_count;
static uint16_t s_rootless_count;
static uint16_t s_soft_reconnect_count;
static uint16_t s_mesh_restart_count;
static uint16_t s_ack_stale_count;
static uint16_t s_tx_without_ack_count;
static uint8_t s_last_parent_disconnect_reason;
static uint8_t s_last_recovery_reason;
static esp_err_t s_last_recovery_err;
static recovery_phase_t s_recovery_phase = RECOVERY_OK;
static bool s_rollback_pending;
static bool s_telemetry_synced;
static uint32_t s_app_started_ms;
static bool s_netif_initialized;
static bool s_event_loop_initialized;
static bool s_mesh_netifs_created;
static bool s_wifi_initialized;
static bool s_wifi_started;
static bool s_runtime_initialized;
static bool s_mesh_initialized;
static bool s_mesh_event_registered;
static bool s_mesh_started;
static bool s_rx_task_started;
static bool s_recovery_task_started;

static uint32_t tick_ms(void)
{
	return (uint32_t)(esp_timer_get_time() / 1000ULL);
}

static bool copy_config_value(uint8_t *destination, size_t destination_size,
			      const char *value, size_t *written)
{
	if (!destination || !value) return false;
	size_t length = strlen(value);
	if (length >= destination_size) return false;
	memset(destination, 0, destination_size);
	memcpy(destination, value, length);
	if (written) *written = length;
	return true;
}

static esp_err_t fill_mesh_config(mesh_cfg_t *config)
{
	if (!config) return ESP_ERR_INVALID_ARG;
	*config = (mesh_cfg_t)MESH_INIT_CONFIG_DEFAULT();
	memcpy(config->mesh_id.addr, MESH_ID, sizeof(MESH_ID));
	config->channel = CONFIG_MESH_CHANNEL;

	size_t ssid_length = 0;
	if (!copy_config_value(config->router.ssid, sizeof(config->router.ssid),
			       CONFIG_MESH_ROUTER_SSID, &ssid_length) ||
	    !copy_config_value(config->router.password, sizeof(config->router.password),
			       CONFIG_MESH_ROUTER_PASSWD, NULL) ||
	    !copy_config_value(config->mesh_ap.password, sizeof(config->mesh_ap.password),
			       CONFIG_MESH_AP_PASSWD, NULL)) {
		ESP_LOGE(TAG, "mesh credential length exceeds ESP-MESH limits");
		return ESP_ERR_INVALID_SIZE;
	}
	config->router.ssid_len = ssid_length;
	config->mesh_ap.max_connection = CONFIG_MESH_AP_CONNECTIONS;
	config->mesh_ap.nonmesh_max_connection = CONFIG_MESH_NON_MESH_AP_CONNECTIONS;
	return ESP_OK;
}

static esp_err_t configure_mesh(void)
{
	esp_err_t err = keemash_mesh_apply_single_root_policy(
		KEEMASH_MESH_ROLE_NODE);
	if (err != ESP_OK) return err;
	if ((err = esp_mesh_set_topology(CONFIG_MESH_TOPOLOGY)) != ESP_OK) return err;
	if ((err = esp_mesh_set_max_layer(CONFIG_MESH_MAX_LAYER)) != ESP_OK) return err;
	if ((err = esp_mesh_set_vote_percentage(1)) != ESP_OK) return err;
	if ((err = esp_mesh_set_xon_qsize(128)) != ESP_OK) return err;
	if ((err = esp_mesh_disable_ps()) != ESP_OK) return err;
	/* default esp_mesh_send block time is FOREVER: one blocked send jams the
	 * single-task TX broker and freezes HELLO retries (root-reboot recovery
	 * livelock). 5 s timeout: fail fast, 5 s HELLO retry recovers. */
	if ((err = esp_mesh_send_block_time(5000)) != ESP_OK) return err;
	/* Encrypted mesh children may be quiet for more than the 10 s default. */
	if ((err = esp_mesh_set_ap_assoc_expire(30)) != ESP_OK) return err;
	if ((err = esp_mesh_set_ap_authmode(CONFIG_MESH_AP_AUTHMODE)) != ESP_OK) return err;

	mesh_cfg_t config;
	if ((err = fill_mesh_config(&config)) != ESP_OK) return err;
	return esp_mesh_set_config(&config);
}

static void update_topology(void)
{
	uint8_t root_mac[6] = {0};
	(void)mesh_v2_node_get_root_mac(root_mac);
	wifi_ap_record_t parent = {0};
	int8_t rssi = 0;
	if (esp_wifi_sta_get_ap_info(&parent) == ESP_OK) rssi = parent.rssi;
	mesh_v2_node_update_topology(s_parent_addr.addr, root_mac,
				     s_layer > 0 ? (uint16_t)s_layer : 0,
				     CONFIG_MESH_MAX_LAYER, rssi, 0);
}

static void update_diagnostics(void)
{
	mesh_v2_node_diag_t diagnostics = {
		.boot_seq = s_boot_seq,
		.last_recovery_action_ms = s_last_recovery_action_ms,
		.last_mesh_send_err = mesh_log_stream_last_send_err(),
		.ack_stale_count = s_ack_stale_count,
		.tx_without_ack_count = s_tx_without_ack_count,
		.reset_reason = (uint16_t)esp_reset_reason(),
		.parent_disconnect_count = s_parent_disconnect_count,
		.no_parent_count = s_no_parent_count,
		.rootless_count = s_rootless_count,
		.soft_reconnect_count = s_soft_reconnect_count,
		.mesh_restart_count = s_mesh_restart_count,
		.last_parent_disconnect_reason = s_last_parent_disconnect_reason,
		.last_recovery_reason = s_last_recovery_reason,
	};
	mesh_v2_node_update_diagnostics(&diagnostics);
	mesh_v2_node_set_recovery_phase((uint8_t)s_recovery_phase);
}

static void request_root_resync(void)
{
	update_topology();
	update_diagnostics();
	(void)mesh_v2_node_force_hello(false);
}

static void send_telemetry_burst(void)
{
	update_topology();
	update_diagnostics();
	mesh_log_stream_kick_nodeinfo_burst();
	(void)mesh_log_stream_send_nodeinfo_now();
	(void)mesh_v2_node_send_topology();
	(void)mesh_v2_node_send_memory();
}

static esp_err_t full_mesh_restart(void)
{
	if (s_mesh_recovering) return ESP_ERR_INVALID_STATE;
	s_mesh_recovering = true;
	if (!mesh_io_pause() || keemash_mesh_ota_receiver_active() ||
	    (s_parent_connected && mesh_v2_node_ack_fresh(ACK_FRESH_MS))) {
		if (s_mesh_started) mesh_io_resume();
		s_mesh_recovering = false;
		return ESP_ERR_INVALID_STATE;
	}
	s_parent_connected = false;
	s_telemetry_synced = false;
	mesh_v2_node_on_mesh_disconnected();
	keemash_mesh_log_stream_on_mesh_disconnected();
	mesh_v2_node_set_root_mac(NULL);
	mesh_log_stream_clear_tx_accepted();

	esp_err_t err;
	if (s_mesh_started) {
		err = esp_mesh_stop();
		if (err != ESP_OK && err != ESP_ERR_MESH_NOT_START) goto done;
		s_mesh_started = false;
		vTaskDelay(pdMS_TO_TICKS(250));
	}
	if (s_mesh_initialized) {
		err = esp_mesh_deinit();
		if (err != ESP_OK && err != ESP_ERR_MESH_NOT_INIT) goto done;
		s_mesh_initialized = false;
	}
	err = esp_mesh_init();
	if (err != ESP_OK) goto done;
	s_mesh_initialized = true;
	err = configure_mesh();
	if (err != ESP_OK) goto done;
	err = esp_mesh_start();
	if (err == ESP_OK) s_mesh_started = true;

done:
	if (s_mesh_started) mesh_io_resume();
	s_last_recovery_err = err;
	s_mesh_recovering = false;
	return err;
}

static void note_transport_disconnected(uint8_t reason, bool parent_event)
{
	uint32_t now = tick_ms();
	if (parent_event) {
		s_parent_disconnect_count++;
		s_last_parent_disconnect_reason = reason;
	}
	s_parent_connected = false;
	s_telemetry_synced = false;
	s_recovery_phase = RECOVERY_RECONNECT;
	if (s_unhealthy_since_ms == 0) s_unhealthy_since_ms = now;
	mesh_v2_node_on_mesh_disconnected();
	keemash_mesh_log_stream_on_mesh_disconnected();
	mesh_v2_node_set_root_mac(NULL);
	mesh_log_stream_clear_tx_accepted();
	heater_display_set_mesh_state(false, false);
}

static esp_err_t reconnect_mesh(bool cycle_parent)
{
	esp_err_t err = ESP_OK;
	if (cycle_parent) {
		err = esp_mesh_disconnect();
		if (err != ESP_OK && err != ESP_ERR_MESH_NOT_START) {
			s_last_recovery_err = err;
			return err;
		}
		vTaskDelay(pdMS_TO_TICKS(250));
	}
	err = esp_mesh_connect();
	s_last_recovery_err = err;
	return err;
}

static void mark_rollback_valid_when_healthy(void)
{
	if (!s_rollback_pending || !heater_controller_ready()) return;
	if (tick_ms() - s_app_started_ms < ROLLBACK_HEALTH_MS) return;
	esp_err_t err = esp_ota_mark_app_valid_cancel_rollback();
	if (err == ESP_OK) {
		s_rollback_pending = false;
		ESP_LOGI(TAG, "OTA rollback: running app marked valid after controller health gate");
	} else {
		ESP_LOGE(TAG, "OTA rollback mark-valid failed: %s", esp_err_to_name(err));
	}
}

static void recovery_task(void *arg)
{
	(void)arg;
	uint32_t last_restart = 0;
	for (;;) {
		vTaskDelay(pdMS_TO_TICKS(RECOVERY_CHECK_MS));
		uint32_t now = tick_ms();
		mark_rollback_valid_when_healthy();
		update_diagnostics();

		bool healthy = s_mesh_started && s_parent_connected && mesh_v2_node_ack_fresh(ACK_FRESH_MS);
		if (!healthy && mesh_restart_due(now, s_unhealthy_since_ms, last_restart,
					       keemash_mesh_ota_receiver_active())) {
			s_recovery_phase = RECOVERY_MESH_RESTART;
			s_mesh_restart_count++;
			s_last_recovery_reason = MESH_V2_RECOVERY_REASON_MESH_RESTART;
			s_last_recovery_action_ms = now;
			esp_err_t err = full_mesh_restart();
			last_restart = tick_ms();
			ESP_LOGW(TAG, "mesh recovery restart: %s", esp_err_to_name(err));
			if (err == ESP_OK) {
				s_unhealthy_since_ms = last_restart;
				s_last_soft_reconnect_ms = 0;
			}
			continue;
		}
		if (!s_mesh_started) continue;
		if (!s_parent_connected) {
			if (s_unhealthy_since_ms == 0) s_unhealthy_since_ms = now;
			uint32_t down_ms = mesh_outage_age(now, s_unhealthy_since_ms);
			if (down_ms >= RECOVERY_ACTION_BACKOFF_MS &&
			    (s_last_soft_reconnect_ms == 0 ||
			     now - s_last_soft_reconnect_ms >= RECOVERY_ACTION_BACKOFF_MS) &&
			    !keemash_mesh_ota_receiver_active()) {
				s_last_soft_reconnect_ms = now;
				s_soft_reconnect_count++;
				s_last_recovery_reason = MESH_V2_RECOVERY_REASON_SOFT_RECONNECT;
				s_last_recovery_action_ms = now;
				esp_err_t err = reconnect_mesh(false);
				if (err != ESP_OK) {
					ESP_LOGW(TAG, "mesh reconnect request failed: %s",
						 esp_err_to_name(err));
				}
			}
			continue;
		}

		if (healthy) {
			if (s_recovery_phase != RECOVERY_OK) {
				ESP_LOGI(TAG, "reliable root handshake restored");
			}
			s_recovery_phase = RECOVERY_OK;
			s_unhealthy_since_ms = 0;
			s_last_recovery_reason = MESH_V2_RECOVERY_REASON_NONE;
			s_last_recovery_err = ESP_OK;
			s_last_soft_reconnect_ms = 0;
			heater_display_set_mesh_state(true, true);
			if (!s_telemetry_synced) {
				s_telemetry_synced = true;
				send_telemetry_burst();
			}
			continue;
		}

		if (s_unhealthy_since_ms == 0) {
			s_unhealthy_since_ms = now;
			s_ack_stale_count++;
		}
		uint32_t down_ms = mesh_outage_age(now, s_unhealthy_since_ms);
		s_recovery_phase = RECOVERY_WAIT_ACK;
		heater_display_set_mesh_state(true, false);
		if (mesh_log_stream_tx_accepted_age_ms() < ACK_FRESH_MS) s_tx_without_ack_count++;

		if (s_last_burst_ms == 0 || now - s_last_burst_ms >= RECOVERY_BURST_MS) {
			s_last_burst_ms = now;
			request_root_resync();
		}
		if (down_ms >= RECOVERY_RECONNECT_MS &&
		    (s_last_soft_reconnect_ms == 0 ||
		     now - s_last_soft_reconnect_ms >= RECOVERY_ACTION_BACKOFF_MS) &&
		    !keemash_mesh_ota_receiver_active()) {
			s_last_soft_reconnect_ms = now;
			s_recovery_phase = RECOVERY_RECONNECT;
			s_soft_reconnect_count++;
			s_last_recovery_reason = MESH_V2_RECOVERY_REASON_SOFT_RECONNECT;
			s_last_recovery_action_ms = now;
			esp_err_t err = reconnect_mesh(true);
			if (err != ESP_OK) {
				ESP_LOGW(TAG, "mesh parent cycle failed: %s",
					 esp_err_to_name(err));
			}
		}
		if (s_last_recovery_log_ms == 0 || now - s_last_recovery_log_ms >= RECOVERY_LOG_MS) {
			s_last_recovery_log_ms = now;
			uint8_t root_mac[6] = {0};
			bool root_known = mesh_v2_node_get_root_mac(root_mac);
			ESP_LOGW(TAG,
				 "root recovery parent=%u root=%s phase=%u down=%lu ack_age=%lu tx=%s recovery=%s",
				 s_parent_connected ? 1U : 0U,
				 root_known ? "known" : "unknown",
				 (unsigned)s_recovery_phase, (unsigned long)down_ms,
				 (unsigned long)mesh_v2_node_ack_age_ms(),
				 esp_err_to_name(mesh_log_stream_last_send_err()),
				 esp_err_to_name(s_last_recovery_err));
		}
	}
}

static void mesh_rx_task(void *arg)
{
	(void)arg;
	uint8_t rx_buffer[RX_SIZE];
	mesh_data_t data = {.data = rx_buffer, .size = sizeof(rx_buffer)};
	mesh_addr_t from;
	int flags = 0;

	while (s_running) {
		if (!mesh_io_enter()) {
			vTaskDelay(pdMS_TO_TICKS(50));
			continue;
		}
		data.size = sizeof(rx_buffer);
		esp_err_t err = esp_mesh_recv(&from, &data, 500, &flags, NULL, 0);
		mesh_io_leave();
		if (err == ESP_ERR_MESH_TIMEOUT) continue;
		if (err != ESP_OK) {
			if (!s_mesh_recovering) ESP_LOGW(TAG, "mesh RX failed: %s", esp_err_to_name(err));
			vTaskDelay(pdMS_TO_TICKS(50));
			continue;
		}
		if (data.size < sizeof(mesh_pkt_hdr_t)) continue;

		const mesh_pkt_hdr_t *header = (const mesh_pkt_hdr_t *)rx_buffer;
		if (header->magic != MESH_PKT_MAGIC) continue;
		if (header->version == MESH_PKT_VERSION_V2) {
			(void)mesh_v2_node_handle_rx(from.addr, rx_buffer, data.size);
			continue;
		}
		if (header->version != MESH_PKT_VERSION) continue;

		switch (header->type) {
		case MESH_TIME_SYNC_TYPE_TIME:
			(void)mesh_time_sync_handle_rx(rx_buffer, data.size);
			break;
		case MESH_LOG_TYPE_CTRL:
			(void)mesh_log_stream_handle_rx(rx_buffer, data.size);
			break;
		case MESH_PKT_TYPE_TEXT:
			if (data.size >= sizeof(mesh_packet_t)) {
				const mesh_packet_t *packet = (const mesh_packet_t *)rx_buffer;
				char text[sizeof(packet->payload)];
				memcpy(text, packet->payload, sizeof(text));
				text[sizeof(text) - 1] = '\0';
				legacy_handle_text(text);
			}
			break;
		case MESH_OTA_TYPE_BEGIN:
		case MESH_OTA_TYPE_DATA:
		case MESH_OTA_TYPE_END:
		case MESH_OTA_TYPE_ABORT:
			(void)keemash_mesh_ota_receiver_handle_rx(rx_buffer, data.size);
			break;
		default:
			break;
		}
	}
	vTaskDelete(NULL);
}

static void on_parent_connected(const mesh_event_connected_t *connected)
{
	s_layer = connected->self_layer;
	memcpy(s_parent_addr.addr, connected->connected.bssid, sizeof(s_parent_addr.addr));
	s_parent_connected = true;
	s_telemetry_synced = false;
	/* A parent event is not proof of root recovery: keep the first deadline. */
	if (s_unhealthy_since_ms == 0) s_unhealthy_since_ms = tick_ms();
	mesh_v2_node_on_mesh_connected();
	keemash_mesh_log_stream_on_mesh_connected();
	heater_display_set_mesh_state(true, false);
	update_topology();
	update_diagnostics();
	request_root_resync();
	send_telemetry_burst();
	ESP_LOGI(TAG, "parent connected layer=%d parent=" MACSTR,
		 s_layer, MAC2STR(s_parent_addr.addr));
}

static void mesh_event_handler(void *arg, esp_event_base_t base,
			       int32_t event_id, void *event_data)
{
	(void)arg;
	(void)base;
	switch (event_id) {
	case MESH_EVENT_STARTED:
		ESP_LOGI(TAG, "mesh started");
		break;
	case MESH_EVENT_STOPPED:
		s_parent_connected = false;
		s_telemetry_synced = false;
		mesh_v2_node_on_mesh_disconnected();
		keemash_mesh_log_stream_on_mesh_disconnected();
		heater_display_set_mesh_state(false, false);
		ESP_LOGW(TAG, "mesh stopped");
		break;
	case MESH_EVENT_PARENT_CONNECTED:
		on_parent_connected((const mesh_event_connected_t *)event_data);
		break;
	case MESH_EVENT_PARENT_DISCONNECTED: {
		const mesh_event_disconnected_t *event = event_data;
		s_last_recovery_reason = MESH_V2_RECOVERY_REASON_PARENT_DISC;
		note_transport_disconnected((uint8_t)event->reason, true);
		ESP_LOGW(TAG, "parent disconnected reason=%d", event->reason);
		break;
	}
	case MESH_EVENT_NO_PARENT_FOUND: {
		const mesh_event_no_parent_found_t *event = event_data;
		s_no_parent_count++;
		s_last_recovery_reason = MESH_V2_RECOVERY_REASON_NO_PARENT;
		if (!s_parent_connected) note_transport_disconnected(0, false);
		ESP_LOGW(TAG, "no parent found scans=%d", event->scan_times);
		break;
	}
	case MESH_EVENT_LAYER_CHANGE:
		s_layer = ((mesh_event_layer_change_t *)event_data)->new_layer;
		update_topology();
		(void)mesh_v2_node_send_topology();
		break;
	case MESH_EVENT_ROOT_ADDRESS: {
		const mesh_event_root_address_t *event = event_data;
		bool changed = memcmp(s_root_mesh_addr.addr, event->addr,
				      sizeof(s_root_mesh_addr.addr)) != 0;
		if (changed) {
			memcpy(s_root_mesh_addr.addr, event->addr, sizeof(s_root_mesh_addr.addr));
			mesh_v2_node_set_root_mac(NULL);
		}
		ESP_LOGI(TAG, "root address=" MACSTR, MAC2STR(event->addr));
		if (s_parent_connected && (changed || !mesh_v2_node_reliable_ready())) {
			mesh_v2_node_kick_root();
		}
		break;
	}
	case MESH_EVENT_NETWORK_STATE: {
		const mesh_event_network_state_t *event = event_data;
		if (event->is_rootless) {
			s_rootless_count++;
			s_last_recovery_reason = MESH_V2_RECOVERY_REASON_ROOTLESS;
			if (s_unhealthy_since_ms == 0) s_unhealthy_since_ms = tick_ms();
			s_telemetry_synced = false;
			mesh_v2_node_forget_root();
			mesh_log_stream_clear_tx_accepted();
			if (s_parent_connected) mesh_v2_node_kick_root();
		}
		break;
	}
	default:
		break;
	}
}

static esp_err_t init_nvs(void)
{
	esp_err_t err = nvs_flash_init();
	if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
		ESP_LOGW(TAG, "NVS requires recovery erase: %s", esp_err_to_name(err));
		err = nvs_flash_erase();
		if (err == ESP_OK) err = nvs_flash_init();
	}
	return err;
}

static void detect_rollback_state(void)
{
	const esp_partition_t *running = esp_ota_get_running_partition();
	esp_ota_img_states_t state;
	if (running && esp_ota_get_state_partition(running, &state) == ESP_OK &&
	    state == ESP_OTA_IMG_PENDING_VERIFY) {
		s_rollback_pending = true;
		ESP_LOGW(TAG, "OTA rollback pending until controller health gate");
	}
}

static esp_err_t initialize_mesh_runtime(void)
{
	esp_err_t err;
	if (!s_netif_initialized) {
		err = esp_netif_init();
		if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return err;
		s_netif_initialized = true;
	}
	if (!s_event_loop_initialized) {
		err = esp_event_loop_create_default();
		if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return err;
		s_event_loop_initialized = true;
	}
	if (!s_mesh_netifs_created) {
		err = esp_netif_create_default_wifi_mesh_netifs(&s_netif_sta, NULL);
		if (err != ESP_OK) return err;
		s_mesh_netifs_created = true;
	}

	if (!s_wifi_initialized) {
		wifi_init_config_t wifi_config = WIFI_INIT_CONFIG_DEFAULT();
		err = esp_wifi_init(&wifi_config);
		if (err != ESP_OK) return err;
		s_wifi_initialized = true;
		err = esp_wifi_set_storage(WIFI_STORAGE_FLASH);
		if (err != ESP_OK) return err;
	}
	if (!s_wifi_started) {
		err = esp_wifi_start();
		if (err != ESP_OK) return err;
		s_wifi_started = true;
	}

	if (!s_runtime_initialized) {
		err = keemash_log_time_vprintf_start();
		if (err != ESP_OK) return err;
		mesh_time_sync_init();
		s_boot_seq = esp_random();
		err = mesh_v2_link_require();
		if (err != ESP_OK) return err;
		mesh_v2_node_set_relay_eligible(KHEATER_RELAY_ELIGIBLE);
		mesh_v2_node_init(TAG);
		mesh_v2_node_enable_capabilities(MESH_V2_CAP_TYPED_SENSOR);
		err = mesh_log_stream_init(TAG);
		if (err != ESP_OK) return err;
		err = keemash_mesh_ota_receiver_start();
		if (err != ESP_OK) return err;
		s_runtime_initialized = true;
	}

	if (!s_mesh_initialized) {
		err = esp_mesh_init();
		if (err != ESP_OK) return err;
		s_mesh_initialized = true;
	}
	if (!s_mesh_event_registered) {
		err = esp_event_handler_register(MESH_EVENT, ESP_EVENT_ANY_ID,
						 mesh_event_handler, NULL);
		if (err != ESP_OK) return err;
		s_mesh_event_registered = true;
	}
	err = configure_mesh();
	if (err != ESP_OK) return err;
	if (!s_mesh_started) {
		err = esp_mesh_start();
		if (err != ESP_OK) return err;
		s_mesh_started = true;
	}

	if (!s_rx_task_started) {
		if (xTaskCreate(mesh_rx_task, "mesh_rx", 6144, NULL, 6, NULL) != pdPASS) {
			return ESP_ERR_NO_MEM;
		}
		s_rx_task_started = true;
	}
	if (!s_recovery_task_started) {
		if (xTaskCreate(recovery_task, "mesh_recovery", 4096, NULL, 5, NULL) != pdPASS) {
			return ESP_ERR_NO_MEM;
		}
		s_recovery_task_started = true;
	}
	return ESP_OK;
}

static void mesh_bootstrap_task(void *arg)
{
	(void)arg;
	for (;;) {
		esp_err_t err = initialize_mesh_runtime();
		if (err == ESP_OK) break;
		ESP_LOGE(TAG, "mesh bootstrap failed: %s; autonomous controller remains active",
			 esp_err_to_name(err));
		vTaskDelay(pdMS_TO_TICKS(MESH_BOOT_RETRY_MS));
	}

	const esp_partition_t *running = esp_ota_get_running_partition();
	ESP_LOGI(TAG,
		 "mesh ready idf=%s app=%s slot=%s flash=%s outputs=OFF relay=%u ps=%u",
		 esp_get_idf_version(), esp_app_get_description()->version,
		 running ? running->label : "?", CONFIG_ESPTOOLPY_FLASHSIZE,
		 KHEATER_RELAY_ELIGIBLE ? 1U : 0U,
		 esp_mesh_is_ps_enabled() ? 1U : 0U);
	vTaskDelete(NULL);
}

static void app_health_task(void *arg)
{
	(void)arg;
	while (s_rollback_pending) {
		mark_rollback_valid_when_healthy();
		vTaskDelay(pdMS_TO_TICKS(1000));
	}
	vTaskDelete(NULL);
}

void app_main(void)
{
	esp_err_t err = heater_output_init_safe();
	if (err != ESP_OK) {
		ESP_LOGE(TAG, "safe GPIO initialization failed: %s", esp_err_to_name(err));
		abort();
	}
	s_app_started_ms = tick_ms();
	detect_rollback_state();

	err = init_nvs();
	if (err != ESP_OK) {
		ESP_LOGE(TAG, "NVS unavailable: %s; controller persistence disabled",
			 esp_err_to_name(err));
	}
	err = heater_controller_init();
	if (err != ESP_OK) {
		ESP_LOGE(TAG, "heater controller initialization failed: %s",
			 esp_err_to_name(err));
		abort();
	}
	err = heater_schedule_start();
	if (err != ESP_OK) {
		ESP_LOGW(TAG, "heater schedule unavailable: %s; controller remains active",
			 esp_err_to_name(err));
	}
	err = heater_i2c_init();
	if (err == ESP_OK) err = heater_climate_start();
	if (err != ESP_OK) ESP_LOGE(TAG, "local climate unavailable: %s", esp_err_to_name(err));
	err = heater_display_start();
	if (err != ESP_OK) {
		ESP_LOGW(TAG, "display unavailable: %s; controller remains active",
			 esp_err_to_name(err));
	}
	err = heater_status_publisher_start();
	if (err != ESP_OK) {
		ESP_LOGW(TAG, "status publisher unavailable: %s",
			 esp_err_to_name(err));
	}

	if (s_rollback_pending &&
	    xTaskCreate(app_health_task, "app_health", 2048, NULL, 4, NULL) != pdPASS) {
		ESP_LOGE(TAG, "failed to create OTA health task");
	}
	if (xTaskCreate(mesh_bootstrap_task, "mesh_boot", 6144, NULL, 5, NULL) != pdPASS) {
		ESP_LOGE(TAG, "failed to create mesh bootstrap; autonomous controller remains active");
	}

	heater_controller_status_t status;
	heater_controller_get_status(&status);
	ESP_LOGI(TAG, "application ready mode=%s outputs=%u%u%u rotation=%u",
		 heater_controller_mode_name(status.mode), status.outputs.fan ? 1U : 0U,
		 status.outputs.heat_low ? 1U : 0U, status.outputs.heat_high ? 1U : 0U,
		 status.outputs.rotation ? 1U : 0U);
}

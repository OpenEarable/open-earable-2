/*
 * Copyright (c) 2023 Nordic Semiconductor ASA
 *
 * SPDX-License-Identifier: LicenseRef-Nordic-5-Clause
 */

#include "bt_mgmt_scan_for_broadcast_internal.h"

#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/zbus/zbus.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/gap.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/bluetooth/audio/audio.h>
#include <zephyr/bluetooth/audio/bap.h>
#include <zephyr/sys/byteorder.h>

#include "bt_mgmt.h"
#include "macros_common.h"
#include "zbus_common.h"

#include <zephyr/logging/log.h>
LOG_MODULE_DECLARE(bt_mgmt_scan);

#define PA_SYNC_SKIP			  2
/* Similar to retries for connections */
#define PA_SYNC_INTERVAL_TO_TIMEOUT_RATIO 20
/* Used if the assistant does not know the interval, in units of 10 ms */
#define PA_SYNC_TIMEOUT_DEFAULT		  1000
#define PAST_WAIT			  K_SECONDS(10)
#define SCAN_WAIT			  K_SECONDS(30)
/* Half duty cycle leaves air time for the phone connection, units of 0.625 ms */
#define SCAN_INTERVAL			  96
#define SCAN_WINDOW			  48

ZBUS_CHAN_DECLARE(bt_mgmt_chan);

enum sync_phase {
	SYNC_IDLE,
	/* Waiting for the phone to transfer its periodic advertising sync */
	SYNC_PAST,
	/* Looking for the broadcaster ourselves */
	SYNC_SCAN,
	/* Broadcaster found, waiting for the first periodic advertisement */
	SYNC_CREATE,
};

/* Bluetooth RX callbacks, the LE Audio thread and the timeout work meet here. */
static K_MUTEX_DEFINE(sync_lock);

static enum sync_phase phase;
static struct bt_le_per_adv_sync *pending_sync;
/* Handed over to the broadcast sink */
static struct bt_le_per_adv_sync *active_sync;

/* The source an assistant selected. Kept while it is out of range. */
static struct {
	bool valid;
	uint8_t src_id;
	uint32_t broadcast_id;
} source;

static uint32_t requested_bis[CONFIG_BT_BAP_BASS_MAX_SUBGROUPS];
static uint8_t received_code[BT_ISO_BROADCAST_CODE_SIZE];

static void sync_timeout_handler(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(sync_timeout_work, sync_timeout_handler);

static void event_publish(const struct bt_mgmt_msg *msg)
{
	int ret = zbus_chan_pub(&bt_mgmt_chan, msg, K_MSEC(5));

	if (ret) {
		LOG_ERR("Failed to publish broadcast event %d: %d", msg->event, ret);
	}
}

static uint16_t interval_to_sync_timeout(uint16_t interval)
{
	if (interval == BT_BAP_PA_INTERVAL_UNKNOWN) {
		return PA_SYNC_TIMEOUT_DEFAULT;
	}

	const uint32_t interval_ms = BT_GAP_PER_ADV_INTERVAL_TO_MS(interval);
	const uint32_t timeout = (interval_ms * PA_SYNC_INTERVAL_TO_TIMEOUT_RATIO) / 10;

	return CLAMP(timeout, BT_GAP_PER_ADV_MIN_TIMEOUT, BT_GAP_PER_ADV_MAX_TIMEOUT);
}

/* Call with sync_lock held. */
static void sync_abort(void)
{
	const enum sync_phase old_phase = phase;
	int ret;

	phase = SYNC_IDLE;
	(void)k_work_cancel_delayable(&sync_timeout_work);

	if (pending_sync != NULL) {
		struct bt_le_per_adv_sync *sync = pending_sync;

		pending_sync = NULL;
		ret = bt_le_per_adv_sync_delete(sync);
		if (ret) {
			LOG_WRN("Failed to cancel PA sync: %d", ret);
		}
	}

	if (old_phase == SYNC_SCAN || old_phase == SYNC_CREATE) {
		ret = bt_le_scan_stop();
		if (ret && ret != -EALREADY) {
			LOG_WRN("Failed to stop scan: %d", ret);
		}
	}
}

/* Call with sync_lock held. */
static int source_scan(void)
{
	int ret = bt_mgmt_scan_start(SCAN_INTERVAL, SCAN_WINDOW, BT_MGMT_SCAN_TYPE_BROADCAST, NULL,
				     source.broadcast_id);

	if (ret) {
		LOG_WRN("Failed to scan for broadcast 0x%06x: %d", source.broadcast_id, ret);
		return ret;
	}

	phase = SYNC_SCAN;
	(void)k_work_reschedule(&sync_timeout_work, SCAN_WAIT);

	return 0;
}

static void sync_timeout_handler(struct k_work *work)
{
	const struct bt_mgmt_msg msg = {.event = BT_MGMT_BROADCAST_SINK_DISABLE};
	enum sync_phase timed_out;
	uint8_t src_id;

	ARG_UNUSED(work);

	/* Never block the system work queue on a Bluetooth callback. */
	if (k_mutex_lock(&sync_lock, K_NO_WAIT)) {
		(void)k_work_schedule(&sync_timeout_work, K_MSEC(50));
		return;
	}

	timed_out = phase;
	src_id = source.src_id;
	if (timed_out != SYNC_IDLE) {
		sync_abort();
		source.valid = false;
	}
	k_mutex_unlock(&sync_lock);

	if (timed_out == SYNC_IDLE) {
		return;
	}

	LOG_INF("Broadcast not found (%s)", timed_out == SYNC_PAST ? "no sync transfer" : "scan");
	(void)bt_bap_scan_delegator_set_pa_state(src_id, timed_out == SYNC_PAST
								 ? BT_BAP_PA_STATE_NO_PAST
								 : BT_BAP_PA_STATE_FAILED);
	/* Free the only receive state, or no other phone could add a source. */
	(void)bt_bap_scan_delegator_rem_src(src_id);
	event_publish(&msg);
}

static bool broadcast_id_cb(struct bt_data *data, void *user_data)
{
	uint32_t *broadcast_id = user_data;

	if (data->type == BT_DATA_SVC_DATA16 &&
	    data->data_len >= BT_UUID_SIZE_16 + BT_AUDIO_BROADCAST_ID_SIZE &&
	    sys_get_le16(data->data) == BT_UUID_BROADCAST_AUDIO_VAL) {
		*broadcast_id = sys_get_le24(data->data + BT_UUID_SIZE_16);
		return false;
	}

	return true;
}

static void scan_recv_cb(const struct bt_le_scan_recv_info *info, struct net_buf_simple *ad)
{
	uint32_t broadcast_id = BRDCAST_ID_NOT_USED;
	int ret;

	/* We are only interested in non-connectable periodic advertisers */
	if (phase != SYNC_SCAN || (info->adv_props & BT_GAP_ADV_PROP_CONNECTABLE) ||
	    info->interval == 0) {
		return;
	}

	bt_data_parse(ad, broadcast_id_cb, &broadcast_id);

	k_mutex_lock(&sync_lock, K_FOREVER);
	if (phase == SYNC_SCAN && broadcast_id == source.broadcast_id) {
		struct bt_le_per_adv_sync_param param = {
			.sid = info->sid,
			.skip = PA_SYNC_SKIP,
			.timeout = interval_to_sync_timeout(info->interval),
		};

		bt_addr_le_copy(&param.addr, info->addr);
		ret = bt_le_per_adv_sync_create(&param, &pending_sync);
		if (ret) {
			LOG_ERR("Could not sync to PA: %d", ret);
			pending_sync = NULL;
		} else {
			phase = SYNC_CREATE;
		}
	}
	k_mutex_unlock(&sync_lock);
}

static struct bt_le_scan_cb scan_callbacks = {
	.recv = scan_recv_cb,
};

static void pa_synced_cb(struct bt_le_per_adv_sync *sync,
			 struct bt_le_per_adv_sync_synced_info *info)
{
	struct bt_mgmt_msg msg = {
		.event = BT_MGMT_PA_SYNCED,
		.pa_sync = sync,
	};
	bool expected;

	k_mutex_lock(&sync_lock, K_FOREVER);
	expected = (phase == SYNC_PAST && info->conn != NULL) ||
		   (phase == SYNC_CREATE && sync == pending_sync);
	if (expected) {
		pending_sync = NULL;
		active_sync = sync;
		msg.broadcast_id = source.broadcast_id;
		sync_abort();
	}
	k_mutex_unlock(&sync_lock);

	if (!expected) {
		LOG_WRN("Dropping unexpected PA sync");
		(void)bt_le_per_adv_sync_delete(sync);
		return;
	}

	LOG_INF("PA synced to broadcast 0x%06x", msg.broadcast_id);
	event_publish(&msg);
}

static void pa_sync_terminated_cb(struct bt_le_per_adv_sync *sync,
				  const struct bt_le_per_adv_sync_term_info *info)
{
	k_mutex_lock(&sync_lock, K_FOREVER);
	if (sync == active_sync) {
		active_sync = NULL;
	}
	if (phase == SYNC_CREATE && sync == pending_sync) {
		/* Not established: keep scanning until the timeout. */
		pending_sync = NULL;
		phase = SYNC_SCAN;
		k_mutex_unlock(&sync_lock);
		return;
	}
	k_mutex_unlock(&sync_lock);

	if (info->reason != BT_HCI_ERR_LOCALHOST_TERM_CONN) {
		const struct bt_mgmt_msg msg = {
			.event = BT_MGMT_PA_SYNC_LOST,
			.pa_sync = sync,
			.pa_sync_term_reason = info->reason,
		};

		LOG_INF("PA sync lost, reason 0x%02x", info->reason);
		event_publish(&msg);
	}
}

static struct bt_le_per_adv_sync_cb sync_callbacks = {
	.synced = pa_synced_cb,
	.term = pa_sync_terminated_cb,
};

static int pa_sync_req_cb(struct bt_conn *conn,
			  const struct bt_bap_scan_delegator_recv_state *recv_state,
			  bool past_avail, uint16_t pa_interval)
{
	int ret = -ENOTSUP;

	LOG_INF("Phone requests broadcast 0x%06x (PAST: %d)", recv_state->broadcast_id, past_avail);

	k_mutex_lock(&sync_lock, K_FOREVER);
	sync_abort();
	source.valid = true;
	source.src_id = recv_state->src_id;
	source.broadcast_id = recv_state->broadcast_id;
	/* bis_sync_req_cb() follows if the phone wants audio right away. */
	memset(requested_bis, 0, sizeof(requested_bis));

	if (past_avail) {
		const struct bt_le_per_adv_sync_transfer_param param = {
			.skip = PA_SYNC_SKIP,
			.timeout = interval_to_sync_timeout(pa_interval),
		};

		ret = bt_le_per_adv_sync_transfer_subscribe(conn, &param);
		if (ret == 0) {
			phase = SYNC_PAST;
			(void)k_work_reschedule(&sync_timeout_work, PAST_WAIT);
			(void)bt_bap_scan_delegator_set_pa_state(source.src_id,
								 BT_BAP_PA_STATE_INFO_REQ);
		} else {
			LOG_WRN("PAST not possible: %d", ret);
		}
	}
	if (ret) {
		ret = source_scan();
	}
	if (ret) {
		source.valid = false;
	}
	k_mutex_unlock(&sync_lock);

	return ret;
}

static void source_drop(void)
{
	const struct bt_mgmt_msg msg = {.event = BT_MGMT_BROADCAST_SINK_DISABLE};

	k_mutex_lock(&sync_lock, K_FOREVER);
	const bool was_pending = phase != SYNC_IDLE;

	sync_abort();
	source.valid = false;
	if (was_pending) {
		(void)bt_bap_scan_delegator_set_pa_state(source.src_id,
							 BT_BAP_PA_STATE_NOT_SYNCED);
	}
	k_mutex_unlock(&sync_lock);

	event_publish(&msg);
}

static int pa_sync_term_req_cb(struct bt_conn *conn,
			       const struct bt_bap_scan_delegator_recv_state *recv_state)
{
	ARG_UNUSED(conn);
	ARG_UNUSED(recv_state);

	source_drop();
	return 0;
}

static int remove_source_cb(struct bt_conn *conn, uint8_t src_id)
{
	ARG_UNUSED(conn);
	ARG_UNUSED(src_id);

	source_drop();
	return 0;
}

static void broadcast_code_cb(struct bt_conn *conn,
			      const struct bt_bap_scan_delegator_recv_state *recv_state,
			      const uint8_t broadcast_code[BT_ISO_BROADCAST_CODE_SIZE])
{
	const struct bt_mgmt_msg msg = {
		.event = BT_MGMT_BROADCAST_CODE_RECEIVED,
		.broadcast_id = recv_state->broadcast_id,
	};

	ARG_UNUSED(conn);

	k_mutex_lock(&sync_lock, K_FOREVER);
	memcpy(received_code, broadcast_code, sizeof(received_code));
	k_mutex_unlock(&sync_lock);
	event_publish(&msg);
}

static int bis_sync_req_cb(struct bt_conn *conn,
			   const struct bt_bap_scan_delegator_recv_state *recv_state,
			   const uint32_t bis_sync_req[CONFIG_BT_BAP_BASS_MAX_SUBGROUPS])
{
	const struct bt_mgmt_msg msg = {.event = BT_MGMT_BROADCAST_BIS_SYNC_REQ};

	ARG_UNUSED(conn);
	ARG_UNUSED(recv_state);

	LOG_DBG("BIS sync request 0x%08x", bis_sync_req[0]);
	k_mutex_lock(&sync_lock, K_FOREVER);
	memcpy(requested_bis, bis_sync_req, sizeof(requested_bis));
	k_mutex_unlock(&sync_lock);
	event_publish(&msg);

	return 0;
}

static struct bt_bap_scan_delegator_cb scan_delegator_cbs = {
	.pa_sync_req = pa_sync_req_cb,
	.pa_sync_term_req = pa_sync_term_req_cb,
	.remove_source = remove_source_cb,
	.broadcast_code = broadcast_code_cb,
	.bis_sync_req = bis_sync_req_cb,
};

void bt_mgmt_broadcast_code_get(uint8_t code[BT_ISO_BROADCAST_CODE_SIZE])
{
	k_mutex_lock(&sync_lock, K_FOREVER);
	memcpy(code, received_code, sizeof(received_code));
	k_mutex_unlock(&sync_lock);
}

void bt_mgmt_broadcast_bis_sync_get(uint32_t bis_sync[CONFIG_BT_BAP_BASS_MAX_SUBGROUPS])
{
	k_mutex_lock(&sync_lock, K_FOREVER);
	memcpy(bis_sync, requested_bis, sizeof(requested_bis));
	k_mutex_unlock(&sync_lock);
}

void bt_mgmt_broadcast_resync(void)
{
	k_mutex_lock(&sync_lock, K_FOREVER);
	/* A new request from the phone takes precedence. */
	if (source.valid && phase == SYNC_IDLE && active_sync == NULL) {
		LOG_INF("Searching for lost broadcast 0x%06x", source.broadcast_id);
		(void)source_scan();
	}
	k_mutex_unlock(&sync_lock);
}

int bt_mgmt_scan_delegator_init(void)
{
	int ret;

	ret = bt_le_per_adv_sync_cb_register(&sync_callbacks);
	if (ret) {
		return ret;
	}

	ret = bt_le_scan_cb_register(&scan_callbacks);
	if (ret) {
		return ret;
	}

	return bt_bap_scan_delegator_register(&scan_delegator_cbs);
}

int bt_mgmt_scan_for_broadcast_start(struct bt_le_scan_param *scan_param, char const *const name,
				     uint32_t brdcast_id)
{
	/* Sources are chosen on the phone, never by name. */
	ARG_UNUSED(name);

	if (brdcast_id == BRDCAST_ID_NOT_USED) {
		return -EINVAL;
	}

	/* A second attempt needs reports of a broadcaster that was already seen. */
	scan_param->options = BT_LE_SCAN_OPT_NONE;

	return bt_le_scan_start(scan_param, NULL);
}

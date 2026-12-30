/*
 * Copyright (c) 2022 Nordic Semiconductor ASA
 *
 * SPDX-License-Identifier: LicenseRef-Nordic-5-Clause
 */

#include "broadcast_sink.h"

#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/zbus/zbus.h>
#include <zephyr/bluetooth/audio/audio.h>
#include <zephyr/bluetooth/audio/bap.h>
#include <zephyr/bluetooth/audio/lc3.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/iso.h>

#include "audio_sdu_timing.h"
#include "bis_select.h"
#include "bt_mgmt.h"
#include "macros_common.h"
#include "zbus_common.h"

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(broadcast_sink, CONFIG_BROADCAST_SINK_LOG_LEVEL);

BUILD_ASSERT(BIS_SELECT_NO_PREFERENCE == BT_BAP_BIS_SYNC_NO_PREF);
BUILD_ASSERT(CONFIG_BT_BAP_BROADCAST_SNK_STREAM_COUNT == 1, "One earphone plays one BIS");

ZBUS_CHAN_DECLARE(le_audio_chan);

struct bis_config {
	uint8_t index;
	uint8_t subgroup;
	enum bis_select_score score;
	int sampling_rate_hz;
	uint32_t pres_delay_us;
};

/* Taken by the LE Audio thread for as long as it needs. Bluetooth RX callbacks
 * only try: BASE and BIGInfo are reported again at the next advertising event.
 */
static K_MUTEX_DEFINE(sink_lock);

static struct bt_bap_broadcast_sink *broadcast_sink;
static struct bt_le_per_adv_sync *current_pa_sync;
static uint32_t current_broadcast_id = BRDCAST_ID_NOT_USED;
static uint32_t requested_bis[CONFIG_BT_BAP_BASS_MAX_SUBGROUPS];
static struct bis_config selected;

static uint8_t broadcast_code[BT_ISO_BROADCAST_CODE_SIZE];
static uint32_t broadcast_code_id = BRDCAST_ID_NOT_USED;

static struct bt_bap_stream audio_stream;
static struct audio_sdu_timing rx_timing;
static atomic_t streaming;
static atomic_t holds;

static le_audio_receive_cb receive_cb;
static enum bt_audio_location own_location;

static void event_publish(enum le_audio_evt_type event)
{
	struct le_audio_msg msg = {
		.event = event,
		.dir = BT_AUDIO_DIR_SINK,
		.broadcast = true,
	};
	int ret = zbus_chan_pub(&le_audio_chan, &msg, LE_AUDIO_ZBUS_EVENT_WAIT_TIME);

	ERR_CHK(ret);
}

/* True from the sync request until the stream has stopped or failed. */
static bool stream_in_use(void)
{
	return audio_stream.ep != NULL;
}

static void stream_started_cb(struct bt_bap_stream *stream)
{
	rx_timing = (struct audio_sdu_timing){0};
	atomic_set(&streaming, true);

	LOG_INF("Broadcast stream started");
	le_audio_print_codec(stream->codec_cfg, BT_AUDIO_DIR_SINK);
	event_publish(LE_AUDIO_EVT_STREAMING);
}

static void stream_stopped_cb(struct bt_bap_stream *stream, uint8_t reason)
{
	ARG_UNUSED(stream);

	atomic_set(&streaming, false);

	if (reason == BT_HCI_ERR_TERM_DUE_TO_MIC_FAIL) {
		LOG_WRN("Wrong broadcast code");
		broadcast_code_id = BRDCAST_ID_NOT_USED;
	}

	LOG_INF("Broadcast stream stopped, reason 0x%02x %s", reason, bt_hci_err_to_str(reason));
	event_publish(LE_AUDIO_EVT_NOT_STREAMING);
}

static void stream_recv_cb(struct bt_bap_stream *stream, const struct bt_iso_recv_info *info,
			   struct net_buf *audio_frame)
{
	struct audio_metadata meta;
	int ret = le_audio_metadata_populate(&meta, stream, info, audio_frame);

	if (ret) {
		LOG_ERR("Failed to populate meta data: %d", ret);
		return;
	}

	/* Mono and foreign channels are played as if they were our own channel. */
	meta.locations = own_location;
	meta.bad_data = meta.bad_data || !(info->flags & BT_ISO_FLAGS_VALID) ||
					audio_frame->len != meta.bytes_per_location
				? own_location
				: 0;

	if (!audio_sdu_timing_resolve(&rx_timing, info->flags & BT_ISO_FLAGS_TS, info->seq_num,
				      info->ts, k_uptime_get_32(), meta.data_len_us,
				      &meta.ref_ts_us)) {
		return;
	}

	receive_cb(audio_frame, &meta, 0);
}

static struct bt_bap_stream_ops stream_ops = {
	.started = stream_started_cb,
	.stopped = stream_stopped_cb,
	.recv = stream_recv_cb,
};

struct base_search {
	const struct bt_audio_codec_cfg *subgroup_cfg;
	struct bis_config best;
	uint8_t subgroup;
};

/* A value of the BIS overrides the one of its subgroup. */
#define CFG_VALUE(_get, _bis, _subgroup)                                                           \
	({                                                                                         \
		int _value = _get(_bis);                                                           \
		_value >= 0 ? _value : _get(_subgroup);                                            \
	})

static int frame_blocks_get(const struct bt_audio_codec_cfg *cfg)
{
	return bt_audio_codec_cfg_get_frame_blocks_per_sdu(cfg, false);
}

static bool bis_cb(const struct bt_bap_base_subgroup_bis *bis, void *user_data)
{
	/* Only used by the Bluetooth RX thread, whose stack is small. */
	static struct bt_audio_codec_cfg cfg;
	struct base_search *search = user_data;
	const struct bt_audio_codec_cfg *subgroup_cfg = search->subgroup_cfg;
	enum bt_audio_location allocation = BT_AUDIO_LOCATION_MONO_AUDIO;

	memset(&cfg, 0, sizeof(cfg));
	cfg.id = BT_HCI_CODING_FORMAT_LC3;
	if (bt_bap_base_subgroup_bis_codec_to_codec_cfg(bis, &cfg)) {
		return true;
	}

	if (bt_audio_codec_cfg_get_chan_allocation(&cfg, &allocation, false) &&
	    bt_audio_codec_cfg_get_chan_allocation(subgroup_cfg, &allocation, false)) {
		allocation = BT_AUDIO_LOCATION_MONO_AUDIO;
	}

	const int freq = CFG_VALUE(bt_audio_codec_cfg_get_freq, &cfg, subgroup_cfg);
	const int duration = CFG_VALUE(bt_audio_codec_cfg_get_frame_dur, &cfg, subgroup_cfg);
	const int octets = CFG_VALUE(bt_audio_codec_cfg_get_octets_per_frame, &cfg, subgroup_cfg);
	const int blocks = CFG_VALUE(frame_blocks_get, &cfg, subgroup_cfg);

	if ((freq != BT_AUDIO_CODEC_CFG_FREQ_16KHZ && freq != BT_AUDIO_CODEC_CFG_FREQ_24KHZ &&
	     freq != BT_AUDIO_CODEC_CFG_FREQ_48KHZ) ||
	    duration != BT_AUDIO_CODEC_CFG_DURATION_10 || blocks > 1 ||
	    octets < LE_AUDIO_SDU_SIZE_OCTETS(CONFIG_LC3_BITRATE_MIN, 10000) ||
	    octets > LE_AUDIO_SDU_SIZE_OCTETS(CONFIG_LC3_BITRATE_MAX, 10000)) {
		LOG_DBG("BIS %u not supported: freq %d dur %d octets %d blocks %d", bis->index,
			freq, duration, octets, blocks);
		return true;
	}

	const enum bis_select_score score = bis_select_rate(requested_bis[search->subgroup],
							    bis->index, allocation, own_location);

	if (score > search->best.score) {
		search->best.index = bis->index;
		search->best.subgroup = search->subgroup;
		search->best.score = score;
		search->best.sampling_rate_hz = bt_audio_codec_cfg_freq_to_freq_hz(freq);
	}

	return true;
}

static bool subgroup_cb(const struct bt_bap_base_subgroup *subgroup, void *user_data)
{
	static struct bt_audio_codec_cfg cfg;
	struct base_search *search = user_data;

	if (search->subgroup >= ARRAY_SIZE(requested_bis)) {
		return false;
	}

	memset(&cfg, 0, sizeof(cfg));
	if (bt_bap_base_subgroup_codec_to_codec_cfg(subgroup, &cfg) == 0 &&
	    cfg.id == BT_HCI_CODING_FORMAT_LC3) {
		search->subgroup_cfg = &cfg;
		(void)bt_bap_base_subgroup_foreach_bis(subgroup, bis_cb, search);
	}
	search->subgroup++;

	return true;
}

static void base_recv_cb(struct bt_bap_broadcast_sink *sink, const struct bt_bap_base *base,
			 size_t base_size)
{
	struct base_search search = {0};

	ARG_UNUSED(base_size);

	if (k_mutex_lock(&sink_lock, K_NO_WAIT)) {
		return;
	}

	if (sink == broadcast_sink && !stream_in_use()) {
		const int pres_delay = bt_bap_base_get_pres_delay(base);

		(void)bt_bap_base_foreach_subgroup(base, subgroup_cb, &search);
		search.best.pres_delay_us =
			bis_select_pres_delay(MAX(pres_delay, 0), CONFIG_AUDIO_MIN_PRES_DLY_US,
					      CONFIG_AUDIO_MAX_PRES_DLY_US);

		if (search.best.index != selected.index) {
			LOG_INF("Selected BIS %u (score %d, %d Hz, delay %d us, using %u us)",
				search.best.index, search.best.score,
				search.best.sampling_rate_hz, pres_delay,
				search.best.pres_delay_us);
		}
		selected = search.best;
	}

	k_mutex_unlock(&sink_lock);
}

static void syncable_cb(struct bt_bap_broadcast_sink *sink, const struct bt_iso_biginfo *biginfo)
{
	struct bt_bap_stream *streams[] = {&audio_stream};
	int ret;

	if (k_mutex_lock(&sink_lock, K_NO_WAIT)) {
		return;
	}

	if (sink != broadcast_sink || stream_in_use() || atomic_get(&holds) != 0 ||
	    selected.score == BIS_SELECT_UNUSABLE) {
		goto unlock;
	}

	if (biginfo->encryption && broadcast_code_id != current_broadcast_id) {
		LOG_DBG("Waiting for the broadcast code");
		goto unlock;
	}

	ret = bt_bap_broadcast_sink_sync(sink, bis_select_bit(selected.index), streams,
					 broadcast_code);
	if (ret) {
		LOG_WRN("Unable to sync to broadcast: %d", ret);
		goto unlock;
	}

	/* Queued before the stream can start, so the decoder is set up in time. */
	event_publish(LE_AUDIO_EVT_CONFIG_RECEIVED);

unlock:
	k_mutex_unlock(&sink_lock);
}

static struct bt_bap_broadcast_sink_cb sink_callbacks = {
	.base_recv = base_recv_cb,
	.syncable = syncable_cb,
};

/* Call with sink_lock held. */
static void stream_stop(void)
{
	int ret;

	if (!stream_in_use()) {
		return;
	}

	ret = bt_bap_broadcast_sink_stop(broadcast_sink);
	if (ret && ret != -EALREADY) {
		LOG_ERR("Failed to stop broadcast stream: %d", ret);
	}
}

/* Call with sink_lock held. */
static int sink_release(void)
{
	int ret;

	stream_stop();

	if (current_pa_sync != NULL) {
		struct bt_le_per_adv_sync *pa_sync = current_pa_sync;

		current_pa_sync = NULL;
		ret = bt_le_per_adv_sync_delete(pa_sync);
		if (ret) {
			LOG_WRN("Failed to delete PA sync: %d", ret);
		}
	}

	if (broadcast_sink != NULL) {
		ret = bt_bap_broadcast_sink_delete(broadcast_sink);
		if (ret) {
			LOG_ERR("Failed to delete broadcast sink: %d", ret);
			return ret;
		}
		broadcast_sink = NULL;
	}
	selected = (struct bis_config){0};

	return 0;
}

int broadcast_sink_pa_sync_set(struct bt_le_per_adv_sync *pa_sync, uint32_t broadcast_id,
			       const uint32_t *bis_sync)
{
	int ret;

	k_mutex_lock(&sink_lock, K_FOREVER);

	ret = sink_release();
	if (ret == 0) {
		memcpy(requested_bis, bis_sync, sizeof(requested_bis));
		ret = bt_bap_broadcast_sink_create(pa_sync, broadcast_id, &broadcast_sink);
	}
	if (ret) {
		LOG_WRN("Failed to create broadcast sink: %d", ret);
		(void)bt_le_per_adv_sync_delete(pa_sync);
	} else {
		current_pa_sync = pa_sync;
		current_broadcast_id = broadcast_id;
	}

	k_mutex_unlock(&sink_lock);

	return ret;
}

void broadcast_sink_pa_sync_lost(const struct bt_le_per_adv_sync *pa_sync)
{
	k_mutex_lock(&sink_lock, K_FOREVER);
	if (pa_sync == current_pa_sync) {
		current_pa_sync = NULL;
	}
	k_mutex_unlock(&sink_lock);
}

bool broadcast_sink_release_orphan(void)
{
	bool released = false;

	k_mutex_lock(&sink_lock, K_FOREVER);
	if (broadcast_sink != NULL && current_pa_sync == NULL && !stream_in_use()) {
		released = sink_release() == 0;
	}
	k_mutex_unlock(&sink_lock);

	return released;
}

void broadcast_sink_bis_request(const uint32_t *bis_sync)
{
	k_mutex_lock(&sink_lock, K_FOREVER);
	memcpy(requested_bis, bis_sync, sizeof(requested_bis));
	if (selected.index != 0U &&
	    !bis_select_is_requested(requested_bis[selected.subgroup], selected.index)) {
		selected = (struct bis_config){0};
		stream_stop();
	}
	k_mutex_unlock(&sink_lock);
}

void broadcast_sink_broadcast_code_set(const uint8_t *code, uint32_t broadcast_id)
{
	k_mutex_lock(&sink_lock, K_FOREVER);
	memcpy(broadcast_code, code, sizeof(broadcast_code));
	broadcast_code_id = broadcast_id;
	k_mutex_unlock(&sink_lock);
}

void broadcast_sink_hold(enum broadcast_sink_hold reason, bool active)
{
	if (!active) {
		atomic_clear_bit(&holds, reason);
		return;
	}

	/* Set the bit first: a sync must not start after the stop below. */
	atomic_set_bit(&holds, reason);
	k_mutex_lock(&sink_lock, K_FOREVER);
	stream_stop();
	k_mutex_unlock(&sink_lock);
}

bool broadcast_sink_is_held(enum broadcast_sink_hold reason)
{
	return atomic_test_bit(&holds, reason);
}

int broadcast_sink_disable(void)
{
	int ret;

	k_mutex_lock(&sink_lock, K_FOREVER);
	ret = sink_release();
	k_mutex_unlock(&sink_lock);

	return ret;
}

bool broadcast_sink_is_streaming(void)
{
	return atomic_get(&streaming) != 0;
}

enum bt_audio_location broadcast_sink_location_get(void)
{
	return own_location;
}

int broadcast_sink_config_get(uint32_t *sampling_rate_hz, uint32_t *pres_delay_us)
{
	int ret = -ENXIO;

	k_mutex_lock(&sink_lock, K_FOREVER);
	if (selected.index != 0U) {
		*sampling_rate_hz = selected.sampling_rate_hz;
		*pres_delay_us = selected.pres_delay_us;
		ret = 0;
	}
	k_mutex_unlock(&sink_lock);

	return ret;
}

int broadcast_sink_adv_populate(struct bt_data *adv_buf, uint8_t adv_buf_vacant)
{
	/* Tells assistants that this device can be sent to a broadcast, BAP 3.9.2. */
	static uint8_t bass_service_data[BT_UUID_SIZE_16];
	uint32_t adv_buf_cnt = 0;
	int ret;

	sys_put_le16(BT_UUID_BASS_VAL, bass_service_data);
	ret = bt_mgmt_adv_buffer_put(adv_buf, &adv_buf_cnt, adv_buf_vacant,
				     sizeof(bass_service_data), BT_DATA_SVC_DATA16,
				     bass_service_data);

	return ret ? ret : adv_buf_cnt;
}

int broadcast_sink_enable(le_audio_receive_cb recv_cb, enum bt_audio_location location)
{
	if (recv_cb == NULL) {
		return -EINVAL;
	}

	receive_cb = recv_cb;
	own_location = location;
	audio_stream.ops = &stream_ops;

	return bt_bap_broadcast_sink_register_cb(&sink_callbacks);
}

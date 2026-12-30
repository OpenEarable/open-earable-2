/*
 * Copyright (c) 2023 Nordic Semiconductor ASA
 *
 * SPDX-License-Identifier: LicenseRef-Nordic-5-Clause
 */

#include "streamctrl.h"

#include <stdio.h>
#include <inttypes.h>
#include <string.h>
#include "common/bt_str.h"
#include <zephyr/zbus/zbus.h>
#include <zephyr/sys/reboot.h>

#include "unicast_server.h"
#include "broadcast_sink.h"
#include "zbus_common.h"
#include "openearable.h"
//#include "led.h"
#include "button_assignments.h"
#include "macros_common.h"
#include "audio_system.h"

#include "bt_le_audio_tx.h"
#include "bt_mgmt.h"
#include "bt_mgmt_conn_interval.h"
#include "bt_rendering_and_capture.h"
#include "audio_datapath.h"
#include "bt_content_ctrl.h"
#include "device_control_service.h"
#include "le_audio.h"
#include "le_audio_rx.h"
#include "fw_info_app.h"

#include "AutoOffManager.h"
#include "BootState.h"
#include "channel_assignment.h"
#include "uicr.h"

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(streamctrl, CONFIG_MAIN_LOG_LEVEL);

BUILD_ASSERT(CONFIG_BT_AUDIO_CONCURRENT_RX_STREAMS_MAX <= CONFIG_AUDIO_DECODE_CHANNELS_MAX);
BUILD_ASSERT(CONFIG_BT_AUDIO_CONCURRENT_TX_STREAMS_MAX <= CONFIG_AUDIO_ENCODE_CHANNELS_MAX);

ZBUS_MSG_SUBSCRIBER_DEFINE(button_evt_sub);

ZBUS_MSG_SUBSCRIBER_DEFINE(le_audio_evt_sub);

ZBUS_CHAN_DECLARE(button_chan);
ZBUS_CHAN_DECLARE(le_audio_chan);
ZBUS_CHAN_DECLARE(bt_mgmt_chan);
ZBUS_CHAN_DECLARE(volume_chan);

ZBUS_OBS_DECLARE(volume_evt_sub);

static struct k_thread button_msg_sub_thread_data;
static struct k_thread le_audio_msg_sub_thread_data;

static k_tid_t button_msg_sub_thread_id;
static k_tid_t le_audio_msg_sub_thread_id;

K_THREAD_STACK_DEFINE(button_msg_sub_thread_stack, CONFIG_BUTTON_MSG_SUB_STACK_SIZE);
K_THREAD_STACK_DEFINE(le_audio_msg_sub_thread_stack, CONFIG_LE_AUDIO_MSG_SUB_STACK_SIZE);

static enum stream_state strm_state = STATE_PAUSED;
static const char le_audio_auto_off_token[] = "LEAudio";

#define MEDIA_DOUBLE_CLICK_MS 400

/* The members below are only used by the LE Audio thread. */

/* Directions in which a unicast stream is enabled or running */
static uint8_t unicast_dirs;
/* Connection that enabled them. Only compared, never dereferenced. */
static const struct bt_conn *unicast_conn;
/* Directions a phone has configured at least once */
static uint8_t unicast_configured_dirs;
/* Directions whose audio settings were replaced by those of a broadcast */
static uint8_t unicast_stale_dirs;
/* The audio system runs for a broadcast */
static bool broadcast_active;

/* Function for handling all stream state changes */
static void stream_state_set(enum stream_state stream_state_new)
{
	strm_state = stream_state_new;
}

static void media_play_pause(void)
{
#if defined(CONFIG_BT_AUDIO_AURACAST_SINK)
	const bool broadcast_paused = broadcast_sink_is_held(BROADCAST_SINK_HOLD_USER);

	if (!bt_content_ctlr_media_state_playing() &&
	    (broadcast_paused || broadcast_sink_is_streaming())) {
		LOG_INF("%s broadcast", broadcast_paused ? "Resume" : "Pause");
		broadcast_sink_hold(BROADCAST_SINK_HOLD_USER, !broadcast_paused);
		return;
	}
#endif

	int ret = bt_content_ctlr_media_state_playing() ? bt_content_ctrl_stop(NULL) :
						       bt_content_ctrl_start(NULL);

	if (ret) {
		LOG_WRN("Could not toggle playback: %d", ret);
	}
}

/**
 * @brief	Handle button activity.
 */
static void button_msg_sub_thread(void)
{
	int ret;
	const struct zbus_channel *chan;
	int64_t click_deadline = 0;

	while (1) {
		struct button_msg msg;
		k_timeout_t timeout = click_deadline ? K_TIMEOUT_ABS_MS(click_deadline) : K_FOREVER;

		ret = zbus_sub_wait_msg(&button_evt_sub, &chan, &msg, timeout);
		if (ret != -ENOMSG) {
			ERR_CHK(ret);
		}

		if (click_deadline && k_uptime_get() >= click_deadline) {
			click_deadline = 0;
			media_play_pause();
		}
		if (ret == -ENOMSG) {
			continue;
		}

		LOG_DBG("Got btn evt from queue - id = %d, action = %d", msg.button_pin,
			msg.button_action);

		if (msg.button_action != BUTTON_RELEASED) {
			// LOG_WRN("Unhandled button action");
			continue;
		}

		switch (msg.button_pin) {
		case BUTTON_PLAY_PAUSE:
			if (IS_ENABLED(CONFIG_WALKIE_TALKIE_DEMO)) {
				LOG_WRN("Play/pause not supported in walkie-talkie mode");
				break;
			}

			if (click_deadline) {
				click_deadline = 0;
				ret = bt_content_ctrl_next_track(NULL);
				if (ret) {
					LOG_WRN("Could not skip track: %d", ret);
				}
			} else {
				/* Wait before toggling so a double click sends only next-track. */
				click_deadline = k_uptime_get() + MEDIA_DOUBLE_CLICK_MS;
			}

			break;

		case BUTTON_VOLUME_UP:
			ret = bt_r_and_c_volume_up();
			if (ret) {
				LOG_WRN("Failed to increase volume: %d", ret);
			}

			break;

		case BUTTON_VOLUME_DOWN:
			ret = bt_r_and_c_volume_down();
			if (ret) {
				LOG_WRN("Failed to decrease volume: %d", ret);
			}

			break;

		case BUTTON_4:
			if (IS_ENABLED(CONFIG_AUDIO_TEST_TONE)) {
				if (IS_ENABLED(CONFIG_WALKIE_TALKIE_DEMO)) {
					LOG_DBG("Test tone is disabled in walkie-talkie mode");
					break;
				}

				if (strm_state != STATE_STREAMING) {
					LOG_WRN("Not in streaming state");
					break;
				}

				ret = audio_system_encode_test_tone_step();
				if (ret) {
					LOG_WRN("Failed to play test tone, ret: %d", ret);
				}

				break;
			}

			break;

		case BUTTON_5:
			if (IS_ENABLED(CONFIG_AUDIO_MUTE)) {
				ret = bt_r_and_c_volume_mute(false);
				if (ret) {
					LOG_WRN("Failed to mute, ret: %d", ret);
				}

				break;
			}

			break;

		default:
			LOG_WRN("Unexpected/unhandled button id: %d", msg.button_pin);
		}

		STACK_USAGE_PRINT("button_msg_thread", &button_msg_sub_thread_data);
	}
}

static void unicast_config_apply(struct bt_conn *conn, enum bt_audio_dir dir)
{
	uint32_t bitrate_bps;
	uint32_t sampling_rate_hz;
	int ret;

	ret = unicast_server_config_get(conn, dir, &bitrate_bps, &sampling_rate_hz, NULL);
	if (ret) {
		LOG_WRN("Failed to get config: %d", ret);
		return;
	}

	LOG_DBG("\tSampling rate: %d Hz", sampling_rate_hz);
	LOG_DBG("\tBitrate (compressed): %d bps", bitrate_bps);

	if (dir == BT_AUDIO_DIR_SINK) {
		ret = audio_system_config_set(VALUE_NOT_SET, VALUE_NOT_SET, sampling_rate_hz);
		ERR_CHK(ret);
	} else if (dir == BT_AUDIO_DIR_SOURCE) {
		ret = audio_system_config_set(sampling_rate_hz, bitrate_bps, VALUE_NOT_SET);
		ERR_CHK(ret);
	}
}

static void unicast_pres_delay_apply(struct bt_conn *conn)
{
	uint32_t pres_delay_us;
	int ret;

	ret = unicast_server_config_get(conn, BT_AUDIO_DIR_SINK, NULL, NULL, &pres_delay_us);
	if (ret) {
		LOG_ERR("Failed to get config: %d", ret);
		return;
	}

	ret = audio_datapath_pres_delay_us_set(pres_delay_us);
	if (ret) {
		LOG_ERR("Failed to set presentation delay to %d", pres_delay_us);
		return;
	}

	LOG_INF("Presentation delay %d us is set by initiator", pres_delay_us);
}

#if defined(CONFIG_BT_AUDIO_AURACAST_SINK)
/* Search again for a broadcast that went out of range, unless a call or music
 * from the phone needs the radio.
 */
static void broadcast_recover(void)
{
	if (!broadcast_sink_is_held(BROADCAST_SINK_HOLD_UNICAST) &&
	    broadcast_sink_release_orphan()) {
		bt_mgmt_broadcast_resync();
	}
}

static void broadcast_config_apply(void)
{
	uint32_t sampling_rate_hz;
	uint32_t pres_delay_us;
	int ret;

	if (broadcast_sink_is_held(BROADCAST_SINK_HOLD_UNICAST)) {
		return;
	}

	ret = broadcast_sink_config_get(&sampling_rate_hz, &pres_delay_us);
	if (ret) {
		LOG_WRN("Failed to get broadcast config: %d", ret);
		return;
	}

	ret = audio_system_config_set(VALUE_NOT_SET, VALUE_NOT_SET, sampling_rate_hz);
	ERR_CHK(ret);
	unicast_stale_dirs = BT_AUDIO_DIR_SINK | BT_AUDIO_DIR_SOURCE;

	ret = audio_datapath_pres_delay_us_set(pres_delay_us);
	if (ret) {
		LOG_ERR("Failed to set presentation delay to %u", pres_delay_us);
	}
}

/* Bluetooth management events that need more time than the listener has. */
static void broadcast_mgmt_evt_handle(const struct bt_mgmt_msg *msg)
{
	uint32_t bis_sync[CONFIG_BT_BAP_BASS_MAX_SUBGROUPS];
	uint8_t code[BT_ISO_BROADCAST_CODE_SIZE];
	bool requested = false;
	int ret;

	switch (msg->event) {
	case BT_MGMT_PA_SYNCED:
		/* Selecting a broadcast on the phone overrides an earlier pause. */
		broadcast_sink_hold(BROADCAST_SINK_HOLD_USER, false);
		bt_mgmt_broadcast_bis_sync_get(bis_sync);
		ret = broadcast_sink_pa_sync_set(msg->pa_sync, msg->broadcast_id, bis_sync);
		if (ret) {
			LOG_ERR("Failed to use broadcast 0x%06x: %d", msg->broadcast_id, ret);
		}
		break;

	case BT_MGMT_PA_SYNC_LOST:
		broadcast_sink_pa_sync_lost(msg->pa_sync);
		broadcast_recover();
		break;

	case BT_MGMT_BROADCAST_BIS_SYNC_REQ:
		bt_mgmt_broadcast_bis_sync_get(bis_sync);
		for (size_t i = 0; i < ARRAY_SIZE(bis_sync); i++) {
			requested |= bis_sync[i] != 0U;
		}
		if (requested) {
			broadcast_sink_hold(BROADCAST_SINK_HOLD_USER, false);
		}
		broadcast_sink_bis_request(bis_sync);
		break;

	case BT_MGMT_BROADCAST_CODE_RECEIVED:
		bt_mgmt_broadcast_code_get(code);
		broadcast_sink_broadcast_code_set(code, msg->broadcast_id);
		break;

	case BT_MGMT_BROADCAST_SINK_DISABLE:
		ret = broadcast_sink_disable();
		if (ret) {
			LOG_ERR("Failed to disable broadcast sink: %d", ret);
		}
		broadcast_sink_hold(BROADCAST_SINK_HOLD_USER, false);
		break;

	default:
		break;
	}
}
#endif /* CONFIG_BT_AUDIO_AURACAST_SINK */

/**
 * @brief	Handle Bluetooth LE audio events.
 */
static void le_audio_msg_sub_thread(void)
{
	int ret;
	uint8_t active_audio_dirs = 0;
	bool audio_prepared = false;
	const struct zbus_channel *chan;

	while (1) {
		union {
			struct le_audio_msg le_audio;
			struct bt_mgmt_msg bt_mgmt;
		} evt;

		ret = zbus_sub_wait_msg(&le_audio_evt_sub, &chan, &evt, K_FOREVER);
		ERR_CHK(ret);

#if defined(CONFIG_BT_AUDIO_AURACAST_SINK)
		if (chan == &bt_mgmt_chan) {
			broadcast_mgmt_evt_handle(&evt.bt_mgmt);
			/* A connection that drops before its stream has started gives
			 * no stop event, which would block the broadcast for good.
			 */
			if (evt.bt_mgmt.event == BT_MGMT_DISCONNECTED && unicast_dirs != 0 &&
			    evt.bt_mgmt.conn == unicast_conn) {
				unicast_dirs = 0;
				if (audio_prepared && strm_state == STATE_PAUSED) {
					audio_prepared = false;
					audio_system_stop();
				}
				broadcast_sink_hold(BROADCAST_SINK_HOLD_UNICAST, false);
				broadcast_recover();
			}
			continue;
		}
#endif

		const struct le_audio_msg msg = evt.le_audio;

		LOG_DBG("Received event = %d, current state = %d", msg.event, strm_state);

		switch (msg.event) {
		case LE_AUDIO_EVT_ENABLING:
			unicast_dirs |= msg.dir;
			unicast_conn = msg.conn;
			broadcast_sink_hold(BROADCAST_SINK_HOLD_UNICAST, true);
			if (broadcast_active) {
				/* Do not wait for the stop event of the broadcast: it
				 * must not end the unicast stream that starts now.
				 */
				broadcast_active = false;
				active_audio_dirs = 0;
				stream_state_set(STATE_PAUSED);
				audio_system_stop();
			}
			if (unicast_stale_dirs) {
				unicast_stale_dirs = 0;
				if (unicast_configured_dirs & BT_AUDIO_DIR_SINK) {
					unicast_config_apply(msg.conn, BT_AUDIO_DIR_SINK);
					unicast_pres_delay_apply(msg.conn);
				}
				if (unicast_configured_dirs & BT_AUDIO_DIR_SOURCE) {
					unicast_config_apply(msg.conn, BT_AUDIO_DIR_SOURCE);
				}
			}

			/* The codec needs longer to start than the central needs to
			 * set up the stream: begin now, or the first frames meet an
			 * audio system that is not running yet.
			 */
			if (strm_state == STATE_STREAMING) {
				break;
			}

			ret = audio_system_start();
			if (ret) {
				LOG_ERR("Failed to start audio system: %d", ret);
				break;
			}
			audio_prepared = true;

			break;

		case LE_AUDIO_EVT_STREAMING:
#if defined(CONFIG_BT_AUDIO_AURACAST_SINK)
			if (msg.broadcast) {
				/* Stopped again before this event was handled */
				if (unicast_dirs != 0 || !broadcast_sink_is_streaming()) {
					break;
				}
				broadcast_active = true;
			}
#endif
			active_audio_dirs |= msg.dir;
			auto_off_prohibit(le_audio_auto_off_token);
			LOG_DBG("LE audio evt streaming");

			if (strm_state == STATE_STREAMING) {
				LOG_DBG("Got streaming event in streaming state");
				if (msg.dir == BT_AUDIO_DIR_SOURCE) {
					audio_system_encoder_start();
				}
				break;
			}

			bt_mgmt_ci_on_stream_started();

			ret = audio_system_start();
			if (ret) {
				LOG_ERR("Failed to start audio system: %d", ret);
				break;
			}
			audio_prepared = false;
			stream_state_set(STATE_STREAMING);
			if (msg.dir == BT_AUDIO_DIR_SOURCE) {
				audio_system_encoder_start();
			}
#if CONFIG_BOARD_NRF5340_AUDIO_DK_NRF5340_CPUAPP
			ret = led_blink(LED_APP_1_BLUE);
			ERR_CHK(ret);
#endif

			break;

		case LE_AUDIO_EVT_NOT_STREAMING:
#if defined(CONFIG_BT_AUDIO_AURACAST_SINK)
			if (msg.broadcast) {
				broadcast_recover();
			} else {
				unicast_dirs &= ~msg.dir;
				if (unicast_dirs == 0) {
					broadcast_sink_hold(BROADCAST_SINK_HOLD_UNICAST, false);
					broadcast_recover();
				}
			}
			/* Only the owner of the audio system may stop it. */
			if (msg.broadcast != broadcast_active) {
				break;
			}
			broadcast_active = false;
#endif
			/* A stopped microphone must not release the playback veto. */
			active_audio_dirs &= ~msg.dir;
			if (active_audio_dirs == 0) {
				auto_off_allow(le_audio_auto_off_token);
			}
			LOG_DBG("LE audio evt not streaming");

			if (strm_state == STATE_PAUSED) {
				LOG_DBG("Got not_streaming event in paused state");
				if (audio_prepared) {
					/* Enabled, but the stream never started. */
					audio_prepared = false;
					audio_system_stop();
				}
				break;
			}

			if (msg.dir == BT_AUDIO_DIR_SOURCE) {
				audio_system_encoder_stop();
			}

			stream_state_set(STATE_PAUSED);
			audio_system_stop();
#if CONFIG_BOARD_NRF5340_AUDIO_DK_NRF5340_CPUAPP
			ret = led_on(LED_APP_1_BLUE);
			ERR_CHK(ret);
#endif

			break;

		case LE_AUDIO_EVT_CONFIG_RECEIVED:
			LOG_DBG("LE audio config received");

#if defined(CONFIG_BT_AUDIO_AURACAST_SINK)
			if (msg.broadcast) {
				broadcast_config_apply();
				break;
			}
#endif
			unicast_configured_dirs |= msg.dir;
			/* A broadcast may be playing: apply this when enabling. */
			if (!unicast_stale_dirs) {
				unicast_config_apply(msg.conn, msg.dir);
			}

			break;

		case LE_AUDIO_EVT_PRES_DELAY_SET:
			LOG_DBG("Set presentation delay");

			if (!unicast_stale_dirs) {
				unicast_pres_delay_apply(msg.conn);
			}

			break;

		case LE_AUDIO_EVT_NO_VALID_CFG:
			LOG_WRN("No valid configurations found, will disconnect");

			ret = bt_mgmt_conn_disconnect(msg.conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
			if (ret) {
				LOG_ERR("Failed to disconnect: %d", ret);
			}

			break;

		case LE_AUDIO_EVT_STREAM_SENT:
			/* Nothing to do. */
			break;

		default:
			LOG_WRN("Unexpected/unhandled le_audio event: %d", msg.event);

			break;
		}

		STACK_USAGE_PRINT("le_audio_msg_thread", &le_audio_msg_sub_thread_data);
	}
}

/**
 * @brief	Create zbus subscriber threads.
 *
 * @return	0 for success, error otherwise.
 */
static int zbus_subscribers_create(void)
{
	int ret;

	button_msg_sub_thread_id = k_thread_create(
		&button_msg_sub_thread_data, button_msg_sub_thread_stack,
		CONFIG_BUTTON_MSG_SUB_STACK_SIZE, (k_thread_entry_t)button_msg_sub_thread, NULL,
		NULL, NULL, K_PRIO_PREEMPT(CONFIG_BUTTON_MSG_SUB_THREAD_PRIO), 0, K_NO_WAIT);
	ret = k_thread_name_set(button_msg_sub_thread_id, "BUTTON_MSG_SUB");
	if (ret) {
		LOG_ERR("Failed to create button_msg thread");
		return ret;
	}

	le_audio_msg_sub_thread_id = k_thread_create(
		&le_audio_msg_sub_thread_data, le_audio_msg_sub_thread_stack,
		CONFIG_LE_AUDIO_MSG_SUB_STACK_SIZE, (k_thread_entry_t)le_audio_msg_sub_thread, NULL,
		NULL, NULL, K_PRIO_PREEMPT(CONFIG_LE_AUDIO_MSG_SUB_THREAD_PRIO), 0, K_NO_WAIT);
	ret = k_thread_name_set(le_audio_msg_sub_thread_id, "LE_AUDIO_MSG_SUB");
	if (ret) {
		LOG_ERR("Failed to create le_audio_msg thread");
		return ret;
	}

	return 0;
}

/**
 * @brief	Zbus listener to receive events from bt_mgmt.
 *
 * @param[in]	chan	Zbus channel.
 *
 * @note	Will in most cases be called from BT_RX context,
 *		so there should not be too much processing done here.
 */
static void bt_mgmt_evt_handler(const struct zbus_channel *chan)
{
	int ret;
	const struct bt_mgmt_msg *msg;
	uint8_t num_conn = 0;

	msg = zbus_chan_const_msg(chan);
	bt_mgmt_num_conn_get(&num_conn);

	switch (msg->event) {
	case BT_MGMT_CONNECTED:
		/* NOTE: The string below is used by the Nordic CI system */
		LOG_INF("Connection event. Num connections: %u", num_conn);

		break;

	case BT_MGMT_DISCONNECTED:
		/* NOTE: The string below is used by the Nordic CI system */
		LOG_INF("Disconnection event. Num connections: %u", num_conn);

		ret = bt_content_ctrl_conn_disconnected(msg->conn);
		if (ret) {
			LOG_ERR("Failed to handle disconnection in content control: %d", ret);
		}

		break;

	case BT_MGMT_SECURITY_CHANGED:
		LOG_INF("Security changed");

		ret = bt_content_ctrl_discover(msg->conn);
		if (ret == -EALREADY) {
			LOG_DBG("Discovery in progress or already done");
		} else if (ret) {
			LOG_ERR("Failed to start discovery of content control: %d", ret);
		}

		break;

	case BT_MGMT_PAIRING_COMPLETE:
		/* Pairing state is handled by the OpenEarable application layer. */
		break;

	case BT_MGMT_PA_SYNCED:
	case BT_MGMT_PA_SYNC_LOST:
	case BT_MGMT_BROADCAST_BIS_SYNC_REQ:
	case BT_MGMT_BROADCAST_CODE_RECEIVED:
	case BT_MGMT_BROADCAST_SINK_DISABLE:
		/* Handled by the LE Audio thread. */
		break;

	default:
		LOG_WRN("Unexpected/unhandled bt_mgmt event: %d", msg->event);

		break;
	}
}

ZBUS_LISTENER_DEFINE(bt_mgmt_evt_listen, bt_mgmt_evt_handler);

/**
 * @brief	Link zbus producers and observers.
 *
 * @return	0 for success, error otherwise.
 */
static int zbus_link_producers_observers(void)
{
	int ret;

	if (!IS_ENABLED(CONFIG_ZBUS)) {
		return -ENOTSUP;
	}

	ret = zbus_chan_add_obs(&button_chan, &button_evt_sub, ZBUS_ADD_OBS_TIMEOUT_MS);
	if (ret) {
		LOG_ERR("Failed to add button sub");
		return ret;
	}

	ret = zbus_chan_add_obs(&le_audio_chan, &le_audio_evt_sub, ZBUS_ADD_OBS_TIMEOUT_MS);
	if (ret) {
		LOG_ERR("Failed to add le_audio sub");
		return ret;
	}

	ret = zbus_chan_add_obs(&bt_mgmt_chan, &bt_mgmt_evt_listen, ZBUS_ADD_OBS_TIMEOUT_MS);
	if (ret) {
		LOG_ERR("Failed to add bt_mgmt sub");
		return ret;
	}

	if (IS_ENABLED(CONFIG_BT_AUDIO_AURACAST_SINK)) {
		ret = zbus_chan_add_obs(&bt_mgmt_chan, &le_audio_evt_sub, ZBUS_ADD_OBS_TIMEOUT_MS);
		if (ret) {
			LOG_ERR("Failed to add broadcast sub");
			return ret;
		}
	}

	ret = zbus_chan_add_obs(&volume_chan, &volume_evt_sub, ZBUS_ADD_OBS_TIMEOUT_MS);
	if (ret) {
		LOG_ERR("Failed to add volume sub");
		return ret;
	}

	return 0;
}

/*
 * @brief  The following configures the data for the extended advertising. This includes the
 *         Audio Stream Control Service requirements [BAP 3.7.2.1.1] in the AUX_ADV_IND Extended
 *         Announcements.
 *
 * @param  ext_adv_buf       Pointer to the bt_data used for extended advertising.
 * @param  ext_adv_buf_size  Size of @p ext_adv_buf.
 * @param  ext_adv_count     Pointer to the number of elements added to @p adv_buf.
 *
 * @return  0 for success, error otherwise.
 */

static int ext_adv_populate(struct bt_data *ext_adv_buf, size_t ext_adv_buf_size,
			    size_t *ext_adv_count)
{
	int ret;
	size_t ext_adv_buf_cnt = 0;

	NET_BUF_SIMPLE_DEFINE_STATIC(uuid_buf, CONFIG_EXT_ADV_UUID_BUF_MAX);

	ext_adv_buf[ext_adv_buf_cnt].type = BT_DATA_UUID16_SOME;
	ext_adv_buf[ext_adv_buf_cnt].data = uuid_buf.data;
	ext_adv_buf_cnt++;

	ret = bt_r_and_c_uuid_populate(&uuid_buf);

	if (ret) {
		LOG_ERR("Failed to add adv data from renderer: %d", ret);
		return ret;
	}

	ret = bt_content_ctrl_uuid_populate(&uuid_buf);

	if (ret) {
		LOG_ERR("Failed to add adv data from content ctrl: %d", ret);
		return ret;
	}

	ret = bt_mgmt_manufacturer_uuid_populate(&uuid_buf, CONFIG_BT_DEVICE_MANUFACTURER_ID);
	if (ret) {
		LOG_ERR("Failed to add adv data with manufacturer ID: %d", ret);
		return ret;
	}

	if (ext_adv_buf_cnt >= ext_adv_buf_size) {
		return -ENOMEM;
	}
	ext_adv_buf[ext_adv_buf_cnt].type = BT_DATA_NAME_COMPLETE;
	ext_adv_buf[ext_adv_buf_cnt].data = bt_get_name();
	ext_adv_buf[ext_adv_buf_cnt].data_len = strlen(bt_get_name());
	ext_adv_buf_cnt++;

	ret = unicast_server_adv_populate(&ext_adv_buf[ext_adv_buf_cnt],
					  ext_adv_buf_size - ext_adv_buf_cnt);

	if (ret < 0) {
		LOG_ERR("Failed to add adv data from unicast server: %d", ret);
		return ret;
	}

	ext_adv_buf_cnt += ret;

#if defined(CONFIG_BT_AUDIO_AURACAST_SINK)
	/* Last, because peer discovery relies on the order of the elements above. */
	ret = broadcast_sink_adv_populate(&ext_adv_buf[ext_adv_buf_cnt],
					  ext_adv_buf_size - ext_adv_buf_cnt);
	if (ret < 0) {
		LOG_ERR("Failed to add adv data from broadcast sink: %d", ret);
		return ret;
	}

	ext_adv_buf_cnt += ret;
#endif

	/* Add the number of UUIDs */
	ext_adv_buf[0].data_len = uuid_buf.len;

	LOG_DBG("Size of adv data: %d, num_elements: %d", sizeof(struct bt_data) * ext_adv_buf_cnt,
		ext_adv_buf_cnt);

	*ext_adv_count = ext_adv_buf_cnt;

	return 0;
}

uint8_t stream_state_get(void)
{
	return strm_state;
}

void streamctrl_send(struct net_buf const *const audio_frame)
{
	int ret;
	static int prev_ret;

	if (strm_state == STATE_STREAMING) {
		ret = unicast_server_send(audio_frame);

		if (ret != 0 && ret != prev_ret) {
			if (ret == -ECANCELED) {
				LOG_WRN("Sending operation cancelled");
			} else {
				LOG_WRN("Problem with sending LE audio data, ret: %d", ret);
			}
		}

		prev_ret = ret;
	}
}

#include <zephyr/bluetooth/audio/csip.h>

#define BT_CSIP_CRYPTO_KEY_SIZE   16
#define BT_CSIP_CRYPTO_SALT_SIZE  16
#define BT_CSIP_CRYPTO_PRAND_SIZE 3
#define BT_CSIP_CRYPTO_HASH_SIZE  3

#define BT_CSIP_CRYPTO_PADDING_SIZE 13
#define BT_CSIP_PADDED_RAND_SIZE    (BT_CSIP_CRYPTO_PADDING_SIZE + BT_CSIP_CRYPTO_PRAND_SIZE)
#define BT_CSIP_R_MASK              BIT_MASK(24) /* r is 24 bit / 3 octet */

static void write_sirk(uint32_t sirk) {
	int ret;
	bt_le_scan_stop();

	ret = uicr_sirk_set(sirk);

	if (ret == 0) sys_reboot(SYS_REBOOT_COLD);
	else LOG_ERR("UICR writing error: %i", ret);
}

// Callback-Funktion für gefundene Geräte
static void device_found(const bt_addr_le_t *addr, int8_t rssi, uint8_t type, struct net_buf_simple *ad)
{
	ARG_UNUSED(rssi);
	ARG_UNUSED(type);

    char addr_str[BT_ADDR_LE_STR_LEN];
    bt_addr_le_to_str(addr, addr_str, sizeof(addr_str));

	bool is_le_audio_device = false;
	bool csis_rsi_found = false;
	bool chip_id_found = false;
	uint8_t csis_rsi[6];
	uint8_t chip_id[8];

    while (ad->len > 0) {
        uint8_t len = net_buf_simple_pull_u8(ad);
        if (len == 0 || len > ad->len) {
            break; // Ungültige Länge
        }

        uint8_t data_type = net_buf_simple_pull_u8(ad);
        const uint8_t *data = ad->data;
        ad->data += len - 1;
        ad->len -= len - 1;

        // Suchen nach 16-bit Service UUIDs (LE Audio Services)
        if (data_type == BT_DATA_SVC_DATA16) {
            for (size_t i = 0; i + 1U < (size_t)(len - 1); i += 2) {
                uint16_t uuid = (data[i + 1] << 8) | data[i];
				if (uuid == BT_UUID_CAS_VAL) {
					is_le_audio_device = true;
                }
            }
        }

		if (is_le_audio_device && data_type == BT_DATA_MANUFACTURER_DATA) {
			if (len > 1U && (size_t)(len - 1U) >= sizeof(chip_id)) {
				memcpy(chip_id, data, sizeof(chip_id));
				chip_id_found = true;
			} else {
				LOG_DBG("Ignoring short manufacturer chip ID (%u bytes)",
					(unsigned int)(len - 1));
			}
        }

		/* A valid RSI contains a 3-byte hash followed by a 3-byte random value. */
		if (data_type == BT_DATA_CSIS_RSI) {
			if (len > 1U && (size_t)(len - 1U) >= sizeof(csis_rsi)) {
				memcpy(csis_rsi, data, sizeof(csis_rsi));
				csis_rsi_found = true;
			} else {
				LOG_DBG("Ignoring short CSIS RSI (%u bytes)", (unsigned int)(len - 1));
			}
		}

		// channel
		// device_id = 0
		// if (channel == 0x1 - this.channel)
		// setSIRK(device_id - 0)
    }

	if (is_le_audio_device) {
		LOG_INF("Found LE-Audio device!");

		/* Do not derive or persist a SIRK without a complete peer identity. */
		if (!chip_id_found) {
			LOG_DBG("Ignoring LE Audio device without manufacturer chip ID");
			return;
		}

		uint32_t hash;
		uint32_t peer_device_id;

		/* Copy from the byte array without alignment or aliasing assumptions. */
		memcpy(&peer_device_id, chip_id, sizeof(peer_device_id));
		uint32_t new_sirk = peer_device_id ^ oe_boot_state.device_id;

		enum audio_channel channel;

		//backup channel
		channel_assignment_get(&channel);

		if (channel == AUDIO_CH_L) {
			LOG_INF("Device ID 1: %016" PRIX64, oe_boot_state.device_id);
			LOG_INF("Device ID 2: %08" PRIX32, peer_device_id);
			LOG_INF("New Sirk: %08" PRIX32, new_sirk);

			//TODO: check if the device wants to pair (sirk == device_id)
			//TODO: check channel

			write_sirk(new_sirk);
		} else if (channel == AUDIO_CH_R) {
			/* Only right-channel matching validates the advertised RSI. */
			if (!csis_rsi_found) {
				LOG_DBG("Ignoring right-channel LE Audio device without CSIS RSI");
				return;
			}

			uint32_t hash_ref =
				(csis_rsi[2] << 16) | (csis_rsi[1] << 8) | csis_rsi[0];
			uint8_t res[BT_CSIP_PADDED_RAND_SIZE];

			uint8_t sirk[BT_CSIP_SIRK_SIZE + 1];
			uint8_t * r = &csis_rsi[3]; //[BT_CSIP_CRYPTO_PRAND_SIZE];
			uint8_t out[BT_CSIP_CRYPTO_HASH_SIZE];

			if ((r[BT_CSIP_CRYPTO_PRAND_SIZE - 1] & BIT(7)) ||
			((r[BT_CSIP_CRYPTO_PRAND_SIZE - 1] & BIT(6)) == 0)) {
				LOG_WRN("Invalid r %s", bt_hex(r, BT_CSIP_CRYPTO_PRAND_SIZE));
			}

			// r' = padding || r
			(void)memset(res + BT_CSIP_CRYPTO_PRAND_SIZE, 0, BT_CSIP_CRYPTO_PADDING_SIZE);
			memcpy(res, r, BT_CSIP_CRYPTO_PRAND_SIZE);

			memset(sirk, 0, BT_CSIP_CRYPTO_KEY_SIZE + 1);
			snprintf(sirk, BT_CSIP_SIRK_SIZE, "%08X", new_sirk);

			int err = bt_encrypt_le(sirk, res, res);
			if (err) {
				LOG_ERR("Failed to calculate CSIS hash: %d", err);
				return;
			}

			memcpy(out, res, BT_CSIP_CRYPTO_HASH_SIZE);

			hash = out[2] << 16 | out[1] << 8 | out[0];

			if (hash_ref == hash) {
				write_sirk(new_sirk);
			}
		}
	}
}

int streamctrl_start() //streamctrl_start
{
	int ret;
	enum bt_audio_location location;
	enum audio_channel channel;
	static struct bt_data ext_adv_buf[CONFIG_EXT_ADV_BUF_MAX];

	LOG_DBG("Main started");

	size_t ext_adv_buf_cnt = 0;

	ret = openearable_init();
	ERR_CHK(ret);

	ret = fw_info_app_print();
	ERR_CHK(ret);

	ret = bt_mgmt_init();
	ERR_CHK(ret);

	ret = auto_off_init();
	ERR_CHK(ret);

	ret = auto_off_register_participant(le_audio_auto_off_token,
			(power_saving_level_t)CONFIG_POWER_SAVING_LEVEL_LEAUDIO);
	ERR_CHK(ret);
	auto_off_allow(le_audio_auto_off_token);

	ret = audio_system_init();
	ERR_CHK(ret);

	ret = zbus_subscribers_create();
	ERR_CHK_MSG(ret, "Failed to create zbus subscriber threads");

	ret = zbus_link_producers_observers();
	ERR_CHK_MSG(ret, "Failed to link zbus producers and observers");

	ret = le_audio_rx_init();
	ERR_CHK_MSG(ret, "Failed to initialize rx path");

	channel_assignment_get(&channel);

	if (channel == AUDIO_CH_L) {
		location = BT_AUDIO_LOCATION_FRONT_LEFT;
	} else {
		location = BT_AUDIO_LOCATION_FRONT_RIGHT;
	}

	ret = unicast_server_enable(le_audio_rx_data_handler, location);
	ERR_CHK_MSG(ret, "Failed to enable LE Audio");

	ret = bt_r_and_c_init();
	ERR_CHK(ret);

	ret = bt_content_ctrl_init();
	ERR_CHK(ret);

	/* Append after every existing static and dynamic service, including VCS.
	 * Do not move this into the alphabetically sorted static service table.
	 */
	ret = device_control_service_register();
	ERR_CHK_MSG(ret, "Failed to register device control service");

#if defined(CONFIG_BT_AUDIO_AURACAST_SINK)
	ret = broadcast_sink_enable(le_audio_rx_data_handler, location);
	ERR_CHK_MSG(ret, "Failed to enable broadcast sink");

	/* Adds a service. It comes last so that all handles known to paired
	 * phones, including those of device control, stay the same.
	 */
	ret = bt_mgmt_scan_delegator_init();
	ERR_CHK_MSG(ret, "Failed to register scan delegator");
#endif

	ret = ext_adv_populate(ext_adv_buf, ARRAY_SIZE(ext_adv_buf), &ext_adv_buf_cnt);
	ERR_CHK(ret);

	ret = bt_mgmt_adv_start(0, ext_adv_buf, ext_adv_buf_cnt, NULL, 0, true);
	ERR_CHK(ret);

	uint32_t sirk = uicr_sirk_get();

	if (sirk == 0xFFFFFFFF) {
		uint32_t standalone = uicr_standalone_get();

		if (standalone == 0) {
			ret = uicr_sirk_set(oe_boot_state.device_id);

			if (ret == 0) sys_reboot(SYS_REBOOT_COLD);
			else LOG_ERR("UICR writing error: %i", ret);
		} else {
			struct bt_le_scan_param *scan_param =
				BT_LE_SCAN_PARAM(NRF_AUDIO_GATEWAY_SCAN_TYPE,
						 BT_LE_SCAN_OPT_FILTER_DUPLICATE, 32, 32);
			
			int err = bt_le_scan_start(scan_param, device_found);
			if (err) LOG_ERR("Scanning failed to start (err %d)", err);
			else LOG_INF("Scanning successfully started");
		}
	}

	return 0;
}

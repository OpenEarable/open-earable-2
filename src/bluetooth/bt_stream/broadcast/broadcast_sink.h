/*
 * Copyright (c) 2023 Nordic Semiconductor ASA
 *
 * SPDX-License-Identifier: LicenseRef-Nordic-5-Clause
 */

/** @file
 * @addtogroup audio_app_bt_stream
 * @{
 * @defgroup broadcast_sink Functions for broadcast sink functionality.
 * @{
 * @brief Auracast (BIS) reception next to the unicast server.
 *
 * The unicast server owns PACS, CAS and CSIS; this module only adds the
 * broadcast stream. Reception starts by itself whenever a source is synced, a
 * BIS is requested and no hold is set, because the controller reports the BIG
 * again at every periodic advertising event.
 */

#ifndef _BROADCAST_SINK_H_
#define _BROADCAST_SINK_H_

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <zephyr/bluetooth/bluetooth.h>

#include "le_audio.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Reasons to keep broadcast audio off without forgetting the source. */
enum broadcast_sink_hold {
	/** A phone uses the audio path for a unicast stream. */
	BROADCAST_SINK_HOLD_UNICAST = 0,
	/** The user paused the broadcast on the earphone. */
	BROADCAST_SINK_HOLD_USER,
};

#if defined(CONFIG_BT_AUDIO_AURACAST_SINK)

/** Add the Broadcast Audio Scan Service data; returns the number of elements or an error. */
int broadcast_sink_adv_populate(struct bt_data *adv_buf, uint8_t adv_buf_vacant);

/** Get sampling rate and presentation delay of the selected broadcast. */
int broadcast_sink_config_get(uint32_t *sampling_rate_hz, uint32_t *pres_delay_us);

/** Use a new periodic advertising sync. Replaces the current source. */
int broadcast_sink_pa_sync_set(struct bt_le_per_adv_sync *pa_sync, uint32_t broadcast_id,
			       const uint32_t *bis_sync);

/** Forget a periodic advertising sync that was lost. Running audio continues. */
void broadcast_sink_pa_sync_lost(const struct bt_le_per_adv_sync *pa_sync);

/** Release a source without periodic sync and audio. Returns true if there was one. */
bool broadcast_sink_release_orphan(void);

/** Apply the BIS_Sync fields, one per subgroup, written by the assistant. */
void broadcast_sink_bis_request(const uint32_t *bis_sync);

/** Store the code of an encrypted broadcast. */
void broadcast_sink_broadcast_code_set(const uint8_t *broadcast_code, uint32_t broadcast_id);

/** Set or clear a hold. Setting one stops running broadcast audio before returning. */
void broadcast_sink_hold(enum broadcast_sink_hold reason, bool active);
bool broadcast_sink_is_held(enum broadcast_sink_hold reason);

/** Stop audio and drop the source. */
int broadcast_sink_disable(void);

bool broadcast_sink_is_streaming(void);

/** Location of the one stream that is played. */
enum bt_audio_location broadcast_sink_location_get(void);

/** Initialize after unicast_server_enable(). */
int broadcast_sink_enable(le_audio_receive_cb recv_cb, enum bt_audio_location location);

#else

static inline bool broadcast_sink_is_held(enum broadcast_sink_hold reason)
{
	(void)reason;
	return false;
}

static inline void broadcast_sink_hold(enum broadcast_sink_hold reason, bool active)
{
	(void)reason;
	(void)active;
}

#endif /* CONFIG_BT_AUDIO_AURACAST_SINK */

#ifdef __cplusplus
}
#endif

/**
 * @}
 * @}
 */

#endif /* _BROADCAST_SINK_H_ */

/* SPDX-License-Identifier: Apache-2.0 */
#ifndef BIS_SELECT_H_
#define BIS_SELECT_H_

#include <stdint.h>

/* Same value as BT_BAP_BIS_SYNC_NO_PREF: the assistant leaves the choice to us. */
#define BIS_SELECT_NO_PREFERENCE 0xFFFFFFFFU
#define BIS_SELECT_INDEX_MAX     31U

/* Higher is better. Hearing the wrong channel is still better than silence. */
enum bis_select_score {
	BIS_SELECT_UNUSABLE = 0,
	BIS_SELECT_OTHER_CHANNEL,
	BIS_SELECT_MONO,
	BIS_SELECT_OWN_CHANNEL,
};

/* Bit 0 of a BIS_Sync field is BIS index 1. */
static inline uint32_t bis_select_bit(uint8_t index)
{
	return (index == 0U || index > BIS_SELECT_INDEX_MAX) ? 0U : 1UL << (index - 1U);
}

static inline int bis_select_is_requested(uint32_t requested, uint8_t index)
{
	return (requested & bis_select_bit(index)) != 0U;
}

/**
 * @brief Rate one BIS of a broadcast for an earphone that plays a single channel.
 *
 * @param requested	BIS_Sync field written by the assistant for the subgroup.
 * @param index		BIS index, starting at 1.
 * @param allocation	Audio channel allocation of the BIS, 0 for mono.
 * @param own_location	Location of this earphone.
 */
static inline enum bis_select_score bis_select_rate(uint32_t requested, uint8_t index,
						    uint32_t allocation, uint32_t own_location)
{
	if (!bis_select_is_requested(requested, index)) {
		return BIS_SELECT_UNUSABLE;
	}
	if (allocation == 0U) {
		return BIS_SELECT_MONO;
	}
	/* Several channels in one BIS need more than the single mono decoder. */
	if ((allocation & (allocation - 1U)) != 0U) {
		return BIS_SELECT_UNUSABLE;
	}
	return (allocation & own_location) != 0U ? BIS_SELECT_OWN_CHANNEL
						 : BIS_SELECT_OTHER_CHANNEL;
}

/* A broadcast source cannot negotiate its presentation delay. Both earphones
 * must therefore move an unsupported value to the same limit to stay in sync.
 */
static inline uint32_t bis_select_pres_delay(uint32_t delay_us, uint32_t min_us, uint32_t max_us)
{
	if (delay_us < min_us) {
		return min_us;
	}
	return delay_us > max_us ? max_us : delay_us;
}

#endif /* BIS_SELECT_H_ */

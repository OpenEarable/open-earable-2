/* SPDX-License-Identifier: Apache-2.0 */
#include <stdint.h>
#include <unity.h>
#include "bis_select.h"

#define MONO  0U
#define LEFT  0x1U
#define RIGHT 0x2U

void setUp(void)
{
}

void test_each_side_prefers_its_own_channel(void)
{
	const uint32_t any = BIS_SELECT_NO_PREFERENCE;

	TEST_ASSERT_EQUAL(BIS_SELECT_OWN_CHANNEL, bis_select_rate(any, 1, LEFT, LEFT));
	TEST_ASSERT_EQUAL(BIS_SELECT_OTHER_CHANNEL, bis_select_rate(any, 2, RIGHT, LEFT));
	TEST_ASSERT_EQUAL(BIS_SELECT_OWN_CHANNEL, bis_select_rate(any, 2, RIGHT, RIGHT));
	TEST_ASSERT_EQUAL(BIS_SELECT_OTHER_CHANNEL, bis_select_rate(any, 1, LEFT, RIGHT));
}

void test_mono_is_better_than_the_other_channel(void)
{
	TEST_ASSERT_EQUAL(BIS_SELECT_MONO,
			  bis_select_rate(BIS_SELECT_NO_PREFERENCE, 1, MONO, RIGHT));
	TEST_ASSERT_TRUE(BIS_SELECT_OWN_CHANNEL > BIS_SELECT_MONO);
	TEST_ASSERT_TRUE(BIS_SELECT_MONO > BIS_SELECT_OTHER_CHANNEL);
	TEST_ASSERT_TRUE(BIS_SELECT_OTHER_CHANNEL > BIS_SELECT_UNUSABLE);
}

void test_two_channels_in_one_bis_cannot_be_decoded(void)
{
	TEST_ASSERT_EQUAL(BIS_SELECT_UNUSABLE,
			  bis_select_rate(BIS_SELECT_NO_PREFERENCE, 1, LEFT | RIGHT, LEFT));
}

void test_only_bis_requested_by_the_phone_are_used(void)
{
	/* Bit 0 is BIS index 1, so this requests BIS 2 only. */
	TEST_ASSERT_EQUAL(BIS_SELECT_UNUSABLE, bis_select_rate(0x2U, 1, LEFT, LEFT));
	TEST_ASSERT_EQUAL(BIS_SELECT_OTHER_CHANNEL, bis_select_rate(0x2U, 2, RIGHT, LEFT));
	/* No BIS requested: the phone paused the broadcast. */
	TEST_ASSERT_EQUAL(BIS_SELECT_UNUSABLE, bis_select_rate(0U, 1, LEFT, LEFT));
}

void test_bis_index_range(void)
{
	TEST_ASSERT_EQUAL_HEX32(0U, bis_select_bit(0));
	TEST_ASSERT_EQUAL_HEX32(0x1U, bis_select_bit(1));
	TEST_ASSERT_EQUAL_HEX32(0x40000000U, bis_select_bit(31));
	TEST_ASSERT_EQUAL_HEX32(0U, bis_select_bit(32));
	TEST_ASSERT_EQUAL(BIS_SELECT_UNUSABLE,
			  bis_select_rate(BIS_SELECT_NO_PREFERENCE, 0, LEFT, LEFT));
}

void test_presentation_delay_is_moved_into_the_supported_range(void)
{
	TEST_ASSERT_EQUAL_UINT32(40000U, bis_select_pres_delay(20000U, 40000U, 60000U));
	TEST_ASSERT_EQUAL_UINT32(45000U, bis_select_pres_delay(45000U, 40000U, 60000U));
	TEST_ASSERT_EQUAL_UINT32(60000U, bis_select_pres_delay(100000U, 40000U, 60000U));
}

extern int unity_main(void);

int main(void)
{
	(void)unity_main();
	return 0;
}

/* SPDX-License-Identifier: MIT */
#ifndef NV_RS_SLEEP_GUARD_H
#define NV_RS_SLEEP_GUARD_H

/* One reference per open, retained picture, display or pending commit.
 * Failure means that system sleep already passed the final empty check. */
bool nv_rs_sleep_get(void);
void nv_rs_sleep_put(void);

#endif

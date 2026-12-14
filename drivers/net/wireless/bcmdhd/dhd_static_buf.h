/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _DHD_STATIC_BUF_H_
#define _DHD_STATIC_BUF_H_

#include <typedefs.h>

#if defined(BCMDHD_MDRIVER) && !defined(DHD_STATIC_IN_DRIVER)
void *dhd_wlan_mem_prealloc(uint bus_type, int index, int section,
			    unsigned long size);
#else
void *dhd_wlan_mem_prealloc(int section, unsigned long size);
#endif

#endif /* _DHD_STATIC_BUF_H_ */

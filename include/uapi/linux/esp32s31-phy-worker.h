/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
#ifndef _UAPI_LINUX_ESP32S31_PHY_WORKER_H
#define _UAPI_LINUX_ESP32S31_PHY_WORKER_H

#include <linux/ioctl.h>
#include <linux/types.h>

/* Experimental, fixed read-only PREPARED worker; not an RF grant. */
#define S31_PHY_WORKER_START	_IO(0xb7, 0)
#define S31_PHY_WORKER_READ_BB	_IOR(0xb7, 1, __u32)

#endif

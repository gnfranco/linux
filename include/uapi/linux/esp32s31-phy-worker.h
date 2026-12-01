/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
#ifndef _UAPI_LINUX_ESP32S31_PHY_WORKER_H
#define _UAPI_LINUX_ESP32S31_PHY_WORKER_H

#include <linux/ioctl.h>
#include <linux/types.h>

/* Experimental, fixed PREPARED worker; not an RF grant. */
#define S31_PHY_WORKER_START	_IO(0xb7, 0)
#define S31_PHY_WORKER_READ_BB	_IOR(0xb7, 1, __u32)

#define S31_PHY_WORKER_CLEAR_BB	_IOW(0xb7, 2, __u32)
#define S31_PHY_WORKER_READ_FE	_IOR(0xb7, 3, __u32)

#define S31_PHY_WORKER_FORCE_FE	_IOW(0xb7, 4, __u32)

#define S31_PHY_WORKER_FREQ_RESET	_IO(0xb7, 5)
#define S31_PHY_WORKER_FREQ_DISABLE	_IO(0xb7, 6)
#define S31_PHY_WORKER_ANA_IDLE	_IO(0xb7, 7)

#define S31_PHY_WORKER_READ_XTAL	_IOR(0xb7, 8, __u32)
#define S31_PHY_WORKER_SET_XTAL	_IOW(0xb7, 9, __u32)

#define S31_PHY_WORKER_READ_RF	_IOR(0xb7, 10, __u32)
#define S31_PHY_WORKER_SET_RF	_IOW(0xb7, 11, __u32)

#define S31_PHY_WORKER_CLOCK_PREFLIGHT	_IO(0xb7, 12)

#define S31_PHY_WORKER_FE_CLOCK	_IO(0xb7, 13)

#define S31_PHY_WORKER_CLOCK_PAIR	_IO(0xb7, 14)

#define S31_PHY_WORKER_BIAS_READ	_IO(0xb7, 15)

#define S31_PHY_WORKER_BIAS_TEST	_IO(0xb7, 16)

#define S31_PHY_WORKER_BIAS_BIT1	_IO(0xb7, 17)

#define S31_PHY_WORKER_BIAS_CTRL	_IO(0xb7, 18)

#define S31_PHY_WORKER_BIAS_VENDOR	_IO(0xb7, 19)
/* Positive BIAS_VENDOR result only under esp,phy-rf-pwr. */
#define S31_PHY_WORKER_RF_PWR_READY	1
/* Terminal BIAS_VENDOR result. External reset is required. */
#define S31_PHY_WORKER_MASTER_TERMINAL	2

#endif

/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _ESP32S31_WIFI_RX_DMA_H
#define _ESP32S31_WIFI_RX_DMA_H

#ifdef __KERNEL__
#include <linux/types.h>
#endif

#define S31_RX_DMA_POOL_START	0x2f030000ULL
#define S31_RX_DMA_POOL_END	0x2f070000ULL
#define S31_RX_DMA_COUNT	4
#define S31_RX_DMA_BUF_SIZE	2216
#define S31_RX_DMA_CAPACITY_1700	1700
#define S31_RX_DMA_DESC_SIZE	12
#define S31_RX_DMA_DESC_BYTES	(S31_RX_DMA_COUNT * S31_RX_DMA_DESC_SIZE)
#define S31_RX_DMA_BUF_BYTES	(S31_RX_DMA_COUNT * S31_RX_DMA_BUF_SIZE)
#define S31_RX_DMA_BYTES	(S31_RX_DMA_DESC_BYTES + S31_RX_DMA_BUF_BYTES)

static inline bool s31_rx_dma_range(u64 addr, u32 bytes)
{
	return !(addr & 3) && addr >= S31_RX_DMA_POOL_START &&
	       addr < S31_RX_DMA_POOL_END && bytes <= S31_RX_DMA_POOL_END - addr;
}

static inline void s31_rx_dma_put_word(u8 *out, u32 word)
{
	out[0] = word;
	out[1] = word >> 8;
	out[2] = word >> 16;
	out[3] = word >> 24;
}

/* desc and buffers are hardware addresses. out is exclusively CPU-accessed. */
static inline bool s31_rx_dma_build_capacity(u8 out[S31_RX_DMA_DESC_BYTES],
					     u64 desc, u64 buffers, u32 capacity)
{
	const u32 control = (1U << 31) | (capacity << 14) | capacity;
	unsigned int i;

	if ((capacity != S31_RX_DMA_BUF_SIZE && capacity != S31_RX_DMA_CAPACITY_1700) ||
	    !s31_rx_dma_range(desc, S31_RX_DMA_DESC_BYTES) ||
	    !s31_rx_dma_range(buffers, S31_RX_DMA_BUF_BYTES) ||
	    (desc < buffers + S31_RX_DMA_BUF_BYTES &&
	     buffers < desc + S31_RX_DMA_DESC_BYTES))
		return false;

	for (i = 0; i < S31_RX_DMA_COUNT; i++) {
		u32 next = i + 1 == S31_RX_DMA_COUNT ? 0 :
			   desc + (i + 1) * S31_RX_DMA_DESC_SIZE;

		s31_rx_dma_put_word(out, control);
		s31_rx_dma_put_word(out + 4, buffers + i * S31_RX_DMA_BUF_SIZE);
		s31_rx_dma_put_word(out + 8, next);
		out += S31_RX_DMA_DESC_SIZE;
	}
	return true;
}

static inline bool s31_rx_dma_build(u8 out[S31_RX_DMA_DESC_BYTES],
				    u64 desc, u64 buffers)
{
	return s31_rx_dma_build_capacity(out, desc, buffers, S31_RX_DMA_BUF_SIZE);
}

#endif

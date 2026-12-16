/*
 * Xilinx Processor System Gigabit Ethernet controller (GEM) driver
 *
 * Copyright (c) 2021, Weidmueller Interface GmbH & Co. KG
 * Copyright (c) 2026, Immo Birnbaum
 * SPDX-License-Identifier: Apache-2.0
 *
 * Known current limitations / TODOs:
 * - Only supports 32-bit addresses in buffer descriptors, therefore
 *   the ZynqMP APU (Cortex-A53 cores) may not be fully supported.
 * - Hardware timestamps not considered.
 * - VLAN tags not considered.
 * - Wake-on-LAN interrupt not supported.
 * - Send function is not SMP-capable (due to single TX done semaphore).
 * - No detailed error handling when evaluating the Interrupt Status,
 *   RX Status and TX Status registers.
 */

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/init.h>
#include <zephyr/sys/__assert.h>
#include <zephyr/cache.h>

#include <zephyr/net/phy.h>
#include <zephyr/net/net_if.h>
#include <zephyr/net/ethernet.h>
#include <ethernet/eth_stats.h>

#include "eth_xlnx_gem_priv.h"

#define LOG_MODULE_NAME eth_xlnx_gem
#define LOG_LEVEL CONFIG_ETHERNET_LOG_LEVEL
#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(LOG_MODULE_NAME);

static int  eth_xlnx_gem_dev_init(const struct device *dev);
static void eth_xlnx_gem_iface_init(struct net_if *iface);
static void eth_xlnx_gem_isr(const struct device *dev);
static int  eth_xlnx_gem_send(const struct device *dev, struct net_pkt *pkt);
static int  eth_xlnx_gem_start_device(const struct device *dev, struct net_if *iface);
static int  eth_xlnx_gem_stop_device(const struct device *dev, struct net_if *iface);
static enum ethernet_hw_caps
	eth_xlnx_gem_get_capabilities(const struct device *dev, struct net_if *iface);
static int  eth_xlnx_gem_get_config(const struct device *dev,
				    struct net_if *iface,
				    enum ethernet_config_type type,
				    struct ethernet_config *config);
static int eth_xlnx_gem_set_config(const struct device *dev,
				   struct net_if *iface,
				   enum ethernet_config_type type,
				   const struct ethernet_config *config);
static const struct device *eth_xlnx_gem_get_phy(const struct device *dev,
						 struct net_if *iface);
#ifdef CONFIG_NET_STATISTICS_ETHERNET
static struct net_stats_eth *eth_xlnx_gem_get_stats(const struct device *dev,
						struct net_if *iface);
#endif

static void eth_xlnx_gem_reset_hw(const struct device *dev);
static void eth_xlnx_gem_set_initial_nwcfg(const struct device *dev);
static int eth_xlnx_gem_set_multicast_filter(const struct device *dev,
					     const struct ethernet_filter *filter);
static void eth_xlnx_gem_set_mac_address(const struct device *dev);
static void eth_xlnx_gem_set_initial_dmacr(const struct device *dev);
static void eth_xlnx_gem_configure_buffers(const struct device *dev);
static void eth_xlnx_gem_rx_invd_buffer(const struct device *dev, uint8_t bd_idx,
					uint32_t length);
static void eth_xlnx_gem_tx_flush_buffer(const struct device *dev, uint8_t bd_idx,
					 uint32_t length);
static void eth_xlnx_gem_tx_lock(const struct device *dev);
static void eth_xlnx_gem_tx_unlock(const struct device *dev);
static void eth_xlnx_gem_submit_work(struct k_work *work);
#ifdef CONFIG_ETH_XLNX_GEM_TX_ASYNC
static uint8_t eth_xlnx_gem_tx_reclaim_frame(const struct device *dev, bool require_used);
static uint8_t eth_xlnx_gem_tx_age_reclaim(const struct device *dev);
#endif
#ifdef CONFIG_NET_STATISTICS_ETHERNET_VENDOR
static void eth_xlnx_gem_refresh_vendor_stats(const struct device *dev);
#endif
static void eth_xlnx_gem_rx_pending_work(struct k_work *item);
static void eth_xlnx_gem_handle_rx_pending(const struct device *dev);
static void eth_xlnx_gem_tx_done_work(struct k_work *item);
static void eth_xlnx_gem_handle_tx_done(const struct device *dev);
static void eth_xlnx_gem_configure_clocks(const struct device *dev,
					  struct phy_link_state *state);
static void eth_xlnx_gem_set_nwcfg_link_speed(const struct device *dev,
					      struct phy_link_state *state);
static void eth_xlnx_gem_phy_cb(const struct device *phy,
				struct phy_link_state *state,
				void *eth_dev);

#ifdef CONFIG_ETH_XLNX_GEM_RX_THREAD
static K_KERNEL_STACK_DEFINE(eth_xlnx_gem_workq_stack,
			     CONFIG_ETH_XLNX_GEM_RX_THREAD_STACK_SIZE);
static struct k_work_q eth_xlnx_gem_workq;

/**
 * @brief Starts the work queue shared by all GEM instances.
 *
 * Runs before any interface is brought up, therefore before the first work
 * item can be submitted from an interrupt.
 *
 * @retval 0 always
 */
static int eth_xlnx_gem_workq_start(void)
{
	struct k_work_queue_config queue_cfg = {
		.name = "gem_rx",
	};

	k_work_queue_start(&eth_xlnx_gem_workq, eth_xlnx_gem_workq_stack,
			   K_KERNEL_STACK_SIZEOF(eth_xlnx_gem_workq_stack),
			   CONFIG_ETH_XLNX_GEM_RX_THREAD_PRIORITY, &queue_cfg);

	return 0;
}

SYS_INIT(eth_xlnx_gem_workq_start, POST_KERNEL, CONFIG_ETH_INIT_PRIORITY);
#endif /* CONFIG_ETH_XLNX_GEM_RX_THREAD */

static DEVICE_API(ethernet, eth_xlnx_gem_apis) = {
	.iface_api.init   = eth_xlnx_gem_iface_init,
	.get_capabilities = eth_xlnx_gem_get_capabilities,
	.get_phy	  = eth_xlnx_gem_get_phy,
	.send		  = eth_xlnx_gem_send,
	.start		  = eth_xlnx_gem_start_device,
	.stop		  = eth_xlnx_gem_stop_device,
	.get_config	  = eth_xlnx_gem_get_config,
	.set_config	  = eth_xlnx_gem_set_config,
#ifdef CONFIG_NET_STATISTICS_ETHERNET
	.get_stats	  = eth_xlnx_gem_get_stats,
#endif
};

/*
 * Insert the configuration & run-time data for all GEM instances which
 * are enabled in the device tree of the current target board.
 */
DT_INST_FOREACH_STATUS_OKAY(ETH_XLNX_GEM_INITIALIZE)

/*
 * If dcache is enabled: RX/TX buffer sizes of all enabled instances
 * must be a multiple of the cache line size
 */

#ifdef CONFIG_DCACHE

#define ETH_XLNX_GEM_BUFFER_SIZE_CHECK(port) \
BUILD_ASSERT((DT_INST_PROP(port, rx_buffer_size) % CONFIG_DCACHE_LINE_SIZE) == 0,\
	     "RX buffer size is not a multiple of the dcache line size for GEM "\
	     "instance " #port);\
BUILD_ASSERT((DT_INST_PROP(port, tx_buffer_size) % CONFIG_DCACHE_LINE_SIZE) == 0,\
	     "TX buffer size is not a multiple of the dcache line size for GEM "\
	     "instance " #port);\
BUILD_ASSERT((ETH_XLNX_GEM_DMA_AREA_ALIGNMENT % CONFIG_DCACHE_LINE_SIZE) == 0,\
	     "DMA memory area alignment is not a multiple of the dcache line "\
	     "size for GEM instance " #port);

DT_INST_FOREACH_STATUS_OKAY(ETH_XLNX_GEM_BUFFER_SIZE_CHECK)

#endif /* CONFIG_DCACHE */

/**
 * @brief GEM device initialization function
 * Initializes the respective GEM controller instance itself and its
 * associated DMA area.
 *
 * @param dev Pointer to the device data
 * @retval 0 if the device initialization completed successfully
 */
static int eth_xlnx_gem_dev_init(const struct device *dev)
{
	DEVICE_DT_INST_ASSUME_ANY(dev);

#if CONFIG_QEMU_TARGET ||\
	DT_ANY_INST_HAS_BOOL_STATUS_OKAY(disable_rx_checksum_offload) ||\
	DT_ANY_INST_HAS_BOOL_STATUS_OKAY(disable_tx_checksum_offload)
	LOG_DBG("At least one GEM instance has hardware checksum offloading disabled");
#endif

	const struct eth_xlnx_gem_dev_cfg *dev_conf __maybe_unused = DEV_CFG(dev);

	/* Precondition checks using assertions */

	/* AMBA AHB configuration options */
	__ASSERT((dev_conf->ahb_burst_length == AHB_BURST_SINGLE ||
		 dev_conf->ahb_burst_length == AHB_BURST_INCR4 ||
		 dev_conf->ahb_burst_length == AHB_BURST_INCR8 ||
		 dev_conf->ahb_burst_length == AHB_BURST_INCR16),
		 "%s AMBA AHB burst length configuration is invalid",
		 dev->name);

	/* HW RX buffer size */
	__ASSERT((dev_conf->hw_rx_buffer_size == HWRX_BUFFER_SIZE_8KB ||
		 dev_conf->hw_rx_buffer_size == HWRX_BUFFER_SIZE_4KB ||
		 dev_conf->hw_rx_buffer_size == HWRX_BUFFER_SIZE_2KB ||
		 dev_conf->hw_rx_buffer_size == HWRX_BUFFER_SIZE_1KB),
		 "%s hardware RX buffer size configuration is invalid",
		 dev->name);

	/* HW RX buffer offset */
	__ASSERT(dev_conf->hw_rx_buffer_offset <= 3,
		 "%s hardware RX buffer offset %u is invalid, must be in "
		 "range 0 to 3", dev->name, dev_conf->hw_rx_buffer_offset);

	/*
	 * RX & TX buffer sizes
	 * RX Buffer size must be a multiple of 64, as the size of the
	 * corresponding DMA receive buffer in AHB system memory is
	 * expressed as n * 64 bytes in the DMA configuration register.
	 */
	__ASSERT(dev_conf->rx_buffer_size % 64 == 0,
		 "%s RX buffer size %u is not a multiple of 64 bytes",
		 dev->name, dev_conf->rx_buffer_size);
	__ASSERT((dev_conf->rx_buffer_size != 0 &&
		 dev_conf->rx_buffer_size <= 16320),
		 "%s RX buffer size %u is invalid, should be >64, "
		 "must be 16320 bytes maximum.", dev->name,
		 dev_conf->rx_buffer_size);
	__ASSERT((dev_conf->tx_buffer_size != 0 &&
		 dev_conf->tx_buffer_size <= 16380),
		 "%s TX buffer size %u is invalid, should be >64, "
		 "must be 16380 bytes maximum.", dev->name,
		 dev_conf->tx_buffer_size);

	/* Map controller & clock control memory areas */
	DEVICE_MMIO_NAMED_MAP(dev, mac, K_MEM_CACHE_NONE);
	DEVICE_MMIO_NAMED_MAP(dev, clkc, K_MEM_CACHE_NONE);

	/*
	 * Initialization procedure as described in the Zynq-7000 TRM,
	 * chapter 16.3.x. MDIO initialization (16.3.4) is handled prior
	 * to the following initialization procedure within the separate
	 * GEM MDIO driver. TX clock divisor configuration (16.3.3) is
	 * handled from within the PHY state change callback function
	 * (if applicable).
	 */
	eth_xlnx_gem_reset_hw(dev);		/* Chapter 16.3.1 */
	eth_xlnx_gem_set_initial_nwcfg(dev);	/* Chapter 16.3.2 */
	eth_xlnx_gem_set_mac_address(dev);	/* Chapter 16.3.2 */
	eth_xlnx_gem_set_initial_dmacr(dev);	/* Chapter 16.3.2 */
	eth_xlnx_gem_configure_buffers(dev);	/* Chapter 16.3.5 */

	return 0;
}

/**
 * @brief GEM associated interface initialization function
 * Initializes the interface associated with a GEM device.
 *
 * @param iface Pointer to the associated interface data struct
 */
static void eth_xlnx_gem_iface_init(struct net_if *iface)
{
	const struct device *dev = net_if_get_device(iface);

	DEVICE_DT_INST_ASSUME_ANY(dev);

	const struct eth_xlnx_gem_dev_cfg *dev_conf = DEV_CFG(dev);
	struct eth_xlnx_gem_dev_data *dev_data = DEV_DATA(dev);
	int ret;

	/* Set the initial contents of the current instance's run-time data */
	dev_data->iface = iface;
	net_if_set_link_addr(iface, dev_data->mac_addr, 6, NET_LINK_ETHERNET);
	ethernet_init(iface);

	/*
	 * Initialize the (delayed) work items for RX pending and TX done
	 * handling.
	 */
	k_work_init(&dev_data->tx_done_work, eth_xlnx_gem_tx_done_work);
	k_work_init(&dev_data->rx_pend_work, eth_xlnx_gem_rx_pending_work);

	/* Initialize TX-related semaphores */
	k_sem_init(&dev_data->tx_done_sem, 0, 1);
	k_sem_init(&dev_data->tx_bd_ring.ring_sem, 1, 1);
#ifdef CONFIG_ETH_XLNX_GEM_TX_RECLAIM
	k_mutex_init(&dev_data->tx_lock);
#endif
#ifdef CONFIG_ETH_XLNX_GEM_TX_ASYNC
	k_sem_init(&dev_data->tx_space_sem, 0, K_SEM_MAX_LIMIT);
#endif

	/* Initialize the device's interrupt */
	dev_conf->config_func(dev);

	/* PHY device is either an actual PHY device or a fixed link */
	net_if_carrier_off(iface);

	ret = phy_link_callback_set(dev_conf->phy_dev, eth_xlnx_gem_phy_cb, (void *)dev);
	if (ret) {
		LOG_ERR_RATELIMIT_RATE(1000, "%s: set PHY callback failed", dev->name);
		return;
	}
}

/**
 * @brief GEM interrupt service routine
 * GEM interrupt service routine. Checks for indications of errors
 * and either immediately handles RX pending / TX complete notifications
 * or defers them to a work queue.
 *
 * @param dev Pointer to the device data
 */
static void eth_xlnx_gem_isr(const struct device *dev)
{
	DEVICE_DT_INST_ASSUME_ANY(dev);

	const struct eth_xlnx_gem_dev_cfg *dev_conf = DEV_CFG(dev);
	struct eth_xlnx_gem_dev_data *dev_data = DEV_DATA(dev);
	uint32_t reg_val;

	/* Read the interrupt status register */
	reg_val = sys_read32(DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_ISR_OFFSET);

	/*
	 * TODO: handling if one or more error flag(s) are set in the
	 * interrupt status register. -> For now, just log them
	 */
	if (reg_val & ETH_XLNX_GEM_IXR_ERRORS_MASK) {
		LOG_ERR_RATELIMIT_RATE(1000, "%s error bit(s) set in Interrupt Status Reg.: 0x%08X",
			dev->name, reg_val);
	}

	/*
	 * Check for the following indications by the controller:
	 * reg_val & 0x00000080 -> gem.intr_status bit [7] = Frame TX complete
	 * reg_val & 0x00000002 -> gem.intr_status bit [1] = Frame received
	 * comp. Zynq-7000 TRM, Chapter B.18, p. 1289/1290.
	 * If the respective condition's handling is configured to be deferred
	 * to the work queue thread, submit the corresponding job to the work
	 * queue, otherwise, handle the condition immediately.
	 */
	if ((reg_val & ETH_XLNX_GEM_IXR_TX_COMPLETE_BIT) != 0) {
		sys_write32(ETH_XLNX_GEM_IXR_TX_COMPLETE_BIT,
			    DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_IDR_OFFSET);
		sys_write32(ETH_XLNX_GEM_IXR_TX_COMPLETE_BIT,
			    DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_ISR_OFFSET);
		if (dev_conf->defer_txd_to_queue) {
			eth_xlnx_gem_submit_work(&dev_data->tx_done_work);
		} else {
			eth_xlnx_gem_handle_tx_done(dev);
		}
	}
	/*
	 * Count what the controller is reporting before the indication is
	 * acknowledged: these two bits are the only evidence that a frame was
	 * lost between the wire and the receive ring.
	 */
	if ((reg_val & ETH_XLNX_GEM_IXR_RX_OVERRUN_BIT) != 0) {
		dev_data->diag.rx_overruns++;
	}
	if ((reg_val & ETH_XLNX_GEM_IXR_RX_USED_BIT) != 0) {
		dev_data->diag.rx_buffer_not_available++;
	}
	if ((reg_val & (ETH_XLNX_GEM_IXR_FRAME_RX_BIT | ETH_XLNX_GEM_IXR_RX_USED_BIT |
		       ETH_XLNX_GEM_IXR_RX_OVERRUN_BIT)) != 0) {
		sys_write32(ETH_XLNX_GEM_IXR_FRAME_RX_BIT,
			    DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_IDR_OFFSET);
		sys_write32(ETH_XLNX_GEM_IXR_FRAME_RX_BIT,
			    DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_ISR_OFFSET);
		if (dev_conf->defer_rxp_to_queue) {
			eth_xlnx_gem_submit_work(&dev_data->rx_pend_work);
		} else {
			eth_xlnx_gem_handle_rx_pending(dev);
		}
	}

	/*
	 * Clear all interrupt status bits so that the interrupt is de-asserted
	 * by the GEM. -> TXSR/RXSR are read/cleared by either eth_xlnx_gem_-
	 * handle_tx_done or eth_xlnx_gem_handle_rx_pending if those actions
	 * are not deferred to the system's work queue for the current inter-
	 * face. If the latter is the case, those registers will be read/
	 * cleared whenever the corresponding work item submitted from within
	 * this ISR is being processed.
	 */
	sys_write32((0xFFFFFFFF & ~(ETH_XLNX_GEM_IXR_FRAME_RX_BIT |
		    ETH_XLNX_GEM_IXR_TX_COMPLETE_BIT)),
		    DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_ISR_OFFSET);
}

/**
 * @brief Invalidates the cache lines holding a received frame fragment.
 * Discards the cache lines covering the part of an RX buffer the controller
 * has just written, so that the subsequent copy to the network packet reads
 * the received data rather than a stale copy.
 *
 * @param dev Pointer to the device data
 * @param bd_idx Index of the RX buffer descriptor whose buffer is to be
 *               invalidated
 * @param length Number of bytes of the received frame held in that buffer
 */
static void eth_xlnx_gem_rx_invd_buffer(const struct device *dev, uint8_t bd_idx,
					uint32_t length)
{
#ifdef CONFIG_DCACHE
	const struct eth_xlnx_gem_dev_cfg *dev_conf = DEV_CFG(dev);
	struct eth_xlnx_gem_dev_data *dev_data = DEV_DATA(dev);
	void *buffer = (void *)(dev_data->rx_bd_ring.first_bd[bd_idx].addr &
				ETH_XLNX_GEM_RX_BD_BUFFER_ADDR_MASK);

#ifdef CONFIG_ETH_XLNX_GEM_FRAME_SIZED_CACHE_OPS
	size_t span = ETH_XLNX_GEM_CACHE_SPAN(length, dev_conf->rx_buffer_size);

	sys_cache_data_invd_range(buffer, span);
#else
	ARG_UNUSED(length);
	sys_cache_data_invd_range(buffer, dev_conf->rx_buffer_size);
#endif
#else
	ARG_UNUSED(dev);
	ARG_UNUSED(bd_idx);
	ARG_UNUSED(length);
#endif
}

/**
 * @brief Writes back the cache lines holding a frame fragment to be sent.
 * Cleans the cache lines covering the part of a TX buffer the send function
 * has just written, so that the controller's DMA reads the data to be sent
 * rather than the previous contents of that buffer.
 *
 * @param dev Pointer to the device data
 * @param bd_idx Index of the TX buffer descriptor whose buffer is to be
 *               flushed
 * @param length Number of bytes of the frame to be sent held in that buffer
 */
static void eth_xlnx_gem_tx_flush_buffer(const struct device *dev, uint8_t bd_idx,
					 uint32_t length)
{
#ifdef CONFIG_DCACHE
	const struct eth_xlnx_gem_dev_cfg *dev_conf = DEV_CFG(dev);
	struct eth_xlnx_gem_dev_data *dev_data = DEV_DATA(dev);
	void *buffer = (void *)(dev_data->first_tx_buffer +
				(dev_conf->tx_buffer_size * bd_idx));

#ifdef CONFIG_ETH_XLNX_GEM_FRAME_SIZED_CACHE_OPS
	size_t span = ETH_XLNX_GEM_CACHE_SPAN(length, dev_conf->tx_buffer_size);

	sys_cache_data_flush_and_invd_range(buffer, span);
#else
	ARG_UNUSED(length);
	sys_cache_data_flush_and_invd_range(buffer, dev_conf->tx_buffer_size);
#endif
#else
	ARG_UNUSED(dev);
	ARG_UNUSED(bd_idx);
	ARG_UNUSED(length);
#endif
}

/**
 * @brief Acquires exclusive access to the current GEM instance's TX path.
 * The single TX done semaphore can only report the completion of one
 * transmission, so a second sender entering the send function while the
 * first one waits for its confirmation would consume that confirmation.
 * Where the driver is configured to recover from a confirmation timeout,
 * senders are serialized so that the outstanding transmission is always
 * the calling thread's own.
 *
 * @param dev Pointer to the device data
 */
static void eth_xlnx_gem_tx_lock(const struct device *dev)
{
#ifdef CONFIG_ETH_XLNX_GEM_TX_RECLAIM
	struct eth_xlnx_gem_dev_data *dev_data = DEV_DATA(dev);

	k_mutex_lock(&dev_data->tx_lock, K_FOREVER);
#else
	ARG_UNUSED(dev);
#endif
}

/**
 * @brief Releases exclusive access to the current GEM instance's TX path.
 *
 * @param dev Pointer to the device data
 */
static void eth_xlnx_gem_tx_unlock(const struct device *dev)
{
#ifdef CONFIG_ETH_XLNX_GEM_TX_RECLAIM
	struct eth_xlnx_gem_dev_data *dev_data = DEV_DATA(dev);

	k_mutex_unlock(&dev_data->tx_lock);
#else
	ARG_UNUSED(dev);
#endif
}

#if defined(CONFIG_ETH_XLNX_GEM_TX_RECLAIM) && !defined(CONFIG_ETH_XLNX_GEM_TX_ASYNC)
/**
 * @brief Returns the descriptors of an abandoned transmission to the TX ring.
 * Called when a transmission's completion notification has timed out, in which
 * case the TX done handler will never account for the buffer descriptors the
 * send function booked out for that transmission. Without this, every timeout
 * permanently reduces the number of descriptors available for transmission
 * until the ring is empty and the interface can no longer send anything.
 *
 * @param dev Pointer to the device data
 * @param first_bd_idx Index of the first BD of the abandoned transmission
 * @param bds_reqd Number of BDs the abandoned transmission booked out
 */
static void eth_xlnx_gem_tx_timeout_reclaim(const struct device *dev, uint8_t first_bd_idx,
					    uint8_t bds_reqd)
{
	const struct eth_xlnx_gem_dev_cfg *dev_conf = DEV_CFG(dev);
	struct eth_xlnx_gem_dev_data *dev_data = DEV_DATA(dev);
	uint8_t curr_bd_idx = first_bd_idx;
	uint8_t bd_iter;

	/* Keep the TX done handler out while the ring's accounting is repaired */
	sys_write32(ETH_XLNX_GEM_IXR_TX_COMPLETE_BIT,
		    DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_IDR_OFFSET);
	if (dev_conf->defer_txd_to_queue) {
		k_sem_take(&(dev_data->tx_bd_ring.ring_sem), K_FOREVER);
	}

	/*
	 * Transmission is serialized, so the abandoned frame is the only one
	 * the controller can still own. If the TX done handler has not
	 * advanced past the frame's first BD, its descriptors are still booked
	 * out and are returned here; if it has, it has returned them already
	 * and the ring needs no repair.
	 */
	if (dev_data->tx_bd_ring.next_to_process == first_bd_idx) {
		for (bd_iter = 0; bd_iter < bds_reqd; bd_iter++) {
			uint32_t reg_ctrl =
				(uint32_t)(&dev_data->tx_bd_ring.first_bd[curr_bd_idx].ctrl);
			uint32_t reg_val = sys_read32(reg_ctrl) & ETH_XLNX_GEM_TX_BD_WRAP_BIT;

			sys_write32(reg_val | ETH_XLNX_GEM_TX_BD_USED_BIT, reg_ctrl);
			curr_bd_idx = (curr_bd_idx + 1) % dev_conf->tx_bd_count;
		}

		dev_data->tx_bd_ring.next_to_process = curr_bd_idx;
		dev_data->tx_bd_ring.free_bds += bds_reqd;
	}

	if (dev_conf->defer_txd_to_queue) {
		k_sem_give(&(dev_data->tx_bd_ring.ring_sem));
	}

	/*
	 * Discard a confirmation that arrives after the timeout: it belongs to
	 * the abandoned frame and would otherwise release the next sender
	 * before that sender's own frame has been transmitted.
	 */
	k_sem_reset(&dev_data->tx_done_sem);
	sys_write32(ETH_XLNX_GEM_IXR_TX_COMPLETE_BIT,
		    DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_IER_OFFSET);
}
#endif /* CONFIG_ETH_XLNX_GEM_TX_RECLAIM && !CONFIG_ETH_XLNX_GEM_TX_ASYNC */

#ifdef CONFIG_ETH_XLNX_GEM_TX_ASYNC
/**
 * @brief Returns the BDs of one finished transmission to the TX ring.
 * Reclaims the transmission at the head of the ring, which is the oldest one
 * still outstanding. The caller must hold the TX ring's protection.
 *
 * @param dev Pointer to the device data
 * @param require_used Only reclaim if the controller has marked the
 *                     transmission's first BD as used, which is how it
 *                     reports that the frame has been transmitted
 * @return Number of BDs returned to the ring, zero if nothing was reclaimed
 */
static uint8_t eth_xlnx_gem_tx_reclaim_frame(const struct device *dev, bool require_used)
{
	const struct eth_xlnx_gem_dev_cfg *dev_conf = DEV_CFG(dev);
	struct eth_xlnx_gem_dev_data *dev_data = DEV_DATA(dev);
	uint8_t outstanding = dev_conf->tx_bd_count - dev_data->tx_bd_ring.free_bds;
	uint8_t curr_bd_idx = dev_data->tx_bd_ring.next_to_process;
	uint8_t bds_processed = 0;
	uint32_t reg_ctrl;
	uint32_t reg_val;

	if (outstanding == 0) {
		return 0;
	}

	reg_ctrl = (uint32_t)(&dev_data->tx_bd_ring.first_bd[curr_bd_idx].ctrl);
	reg_val = sys_read32(reg_ctrl);
	if (require_used && (reg_val & ETH_XLNX_GEM_TX_BD_USED_BIT) == 0) {
		/* Still owned by the controller: not transmitted yet. */
		return 0;
	}

	/*
	 * Walk to the end of this transmission, resetting each BD's control
	 * word to its 'wrap' bit plus 'used', which is the idle state the
	 * send function expects to find. The walk is bounded by the number of
	 * BDs actually outstanding, so a control word whose 'last' bit was
	 * corrupted cannot take it into a later transmission.
	 */
	do {
		++bds_processed;

		/*
		 * TODO Evaluate error flags from current BD control word
		 * here for proper error handling
		 */

		sys_write32((reg_val & ETH_XLNX_GEM_TX_BD_WRAP_BIT) |
			    ETH_XLNX_GEM_TX_BD_USED_BIT, reg_ctrl);

		if ((reg_val & ETH_XLNX_GEM_TX_BD_LAST_BIT) != 0) {
			break;
		}

		curr_bd_idx = (curr_bd_idx + 1) % dev_conf->tx_bd_count;
		reg_ctrl = (uint32_t)(&dev_data->tx_bd_ring.first_bd[curr_bd_idx].ctrl);
		reg_val = sys_read32(reg_ctrl);
	} while (bds_processed < outstanding);

	dev_data->tx_bd_ring.next_to_process =
		(dev_data->tx_bd_ring.next_to_process + bds_processed) % dev_conf->tx_bd_count;
	dev_data->tx_bd_ring.free_bds += bds_processed;

	return bds_processed;
}

/**
 * @brief Returns the descriptors of a transmission that never completed.
 * Nothing waits for an asynchronous transmission, so the controller reporting
 * no completion for a whole timeout is the only sign that the transmission at
 * the head of the ring is not going to finish. Returning its descriptors makes
 * such a controller cost frames instead of the ring.
 *
 * Called from the send function, which holds the transmit lock, so no other
 * thread is manipulating the ring; the TX done handler is kept out the same
 * way the send function keeps it out of its own ring update.
 *
 * @param dev Pointer to the device data
 * @return Number of BDs returned to the ring, zero if nothing was reclaimed
 */
static uint8_t eth_xlnx_gem_tx_age_reclaim(const struct device *dev)
{
	const struct eth_xlnx_gem_dev_cfg *dev_conf = DEV_CFG(dev);
	struct eth_xlnx_gem_dev_data *dev_data = DEV_DATA(dev);
	uint8_t reclaimed;

	if (dev_conf->defer_txd_to_queue) {
		k_sem_take(&(dev_data->tx_bd_ring.ring_sem), K_FOREVER);
	} else {
		sys_write32(ETH_XLNX_GEM_IXR_TX_COMPLETE_BIT,
			    DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_IDR_OFFSET);
	}

	reclaimed = eth_xlnx_gem_tx_reclaim_frame(dev, false);

	if (dev_conf->defer_txd_to_queue) {
		k_sem_give(&(dev_data->tx_bd_ring.ring_sem));
	} else {
		sys_write32(ETH_XLNX_GEM_IXR_TX_COMPLETE_BIT,
			    DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_IER_OFFSET);
	}

	if (reclaimed != 0) {
		dev_data->diag.tx_age_reclaims++;
		LOG_ERR_RATELIMIT_RATE(1000, "%s TX confirmation timed out", dev->name);
#ifdef CONFIG_NET_STATISTICS_ETHERNET
		dev_data->stats.tx_timeout_count++;
#endif
	}

	return reclaimed;
}

#endif /* CONFIG_ETH_XLNX_GEM_TX_ASYNC */

/**
 * @brief GEM data send function
 * GEM data send function. Blocks until a TX complete notification has been
 * received & processed.
 *
 * @param dev Pointer to the device data
 * @param pkt Pointer to the data packet to be sent
 * @retval -EINVAL in case of invalid parameters, e.g. zero data length
 * @retval -EIO in case of:
 *         (1) the attempt to TX data while the device is stopped,
 *             the interface is down or the link is down,
 *         (2) the attempt to TX data while no free buffers are available
 *             in the DMA memory area,
 *         (3) the transmission completion notification timing out
 * @retval 0 if the packet was transmitted successfully
 */
static int eth_xlnx_gem_send(const struct device *dev, struct net_pkt *pkt)
{
	DEVICE_DT_INST_ASSUME_ANY(dev);

	const struct eth_xlnx_gem_dev_cfg *dev_conf = DEV_CFG(dev);
	struct eth_xlnx_gem_dev_data *dev_data = DEV_DATA(dev);

	uint16_t tx_data_length;
	uint16_t tx_data_remaining;
	void *tx_buffer_offs;

	uint8_t bds_reqd;
	uint8_t curr_bd_idx;
	uint8_t first_bd_idx;

	mem_addr_t reg_ctrl;
	uint32_t reg_val;
#ifdef CONFIG_ETH_XLNX_GEM_TX_ASYNC
	bool aged = false;
#else
	int sem_status;
#endif

	tx_data_length = tx_data_remaining = net_pkt_get_len(pkt);
	if (tx_data_length == 0) {
		LOG_ERR_RATELIMIT_RATE(1000, "%s cannot TX, zero packet length", dev->name);
#ifdef CONFIG_NET_STATISTICS_ETHERNET
		dev_data->stats.errors.tx++;
#endif
		return -EINVAL;
	}

	/*
	 * Check if enough buffer descriptors are available for the amount
	 * of data to be transmitted, update the free BD count if this is
	 * the case. Update the 'next to use' BD index in the TX BD ring if
	 * sufficient space is available. If TX done handling, where the BD
	 * ring's data is accessed as well, is performed via the system work
	 * queue, protect against interruptions during the update of the BD
	 * ring's data by taking the ring's semaphore. If TX done handling
	 * is performed within the ISR, protect against interruptions by
	 * disabling the TX done interrupt source.
	 */
	bds_reqd = (uint8_t)((tx_data_length + (dev_conf->tx_buffer_size - 1)) /
		   dev_conf->tx_buffer_size);

	eth_xlnx_gem_tx_lock(dev);

#ifdef CONFIG_ETH_XLNX_GEM_TX_ASYNC
claim_bds:
#endif
	if (dev_conf->defer_txd_to_queue) {
		k_sem_take(&(dev_data->tx_bd_ring.ring_sem), K_FOREVER);
	} else {
		sys_write32(ETH_XLNX_GEM_IXR_TX_COMPLETE_BIT,
			    DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_IDR_OFFSET);
	}

	if (bds_reqd > dev_data->tx_bd_ring.free_bds) {
		dev_data->diag.tx_ring_full++;
		if (dev_conf->defer_txd_to_queue) {
			k_sem_give(&(dev_data->tx_bd_ring.ring_sem));
		} else {
			sys_write32(ETH_XLNX_GEM_IXR_TX_COMPLETE_BIT,
				    DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_IER_OFFSET);
		}

#ifdef CONFIG_ETH_XLNX_GEM_TX_ASYNC
		/*
		 * A full ring is the back pressure that bounds how many
		 * transmissions this driver keeps in flight: wait for a
		 * completion to return descriptors rather than drop the frame.
		 * The transmit lock is still held, so senders queue behind this
		 * one in the order in which they arrived.
		 */
		if (k_sem_take(&dev_data->tx_space_sem,
			       K_MSEC(CONFIG_ETH_XLNX_GEM_TX_ASYNC_TIMEOUT_MS)) == 0) {
			goto claim_bds;
		}
		dev_data->diag.tx_send_timeouts++;

		/*
		 * Not one completion in a whole timeout, which is the age at
		 * which the blocking send function gives up on a transmission:
		 * return the descriptors of the transmission at the head of
		 * the ring and try once more. At most one transmission is
		 * abandoned per call, so a wedged controller is unpicked one
		 * frame at a time instead of this call taking the ring's worth
		 * of timeouts.
		 */
		if (!aged && eth_xlnx_gem_tx_age_reclaim(dev) != 0) {
			aged = true;
			goto claim_bds;
		}
#endif

		LOG_ERR_RATELIMIT_RATE(1000, "%s cannot TX, packet length %hu requires "
			"%hhu BDs, current free count = %hhu",
			dev->name, tx_data_length, bds_reqd,
			dev_data->tx_bd_ring.free_bds);
#ifdef CONFIG_NET_STATISTICS_ETHERNET
		dev_data->stats.tx_dropped++;
#endif
		eth_xlnx_gem_tx_unlock(dev);
		return -EIO;
	}

	curr_bd_idx = first_bd_idx = dev_data->tx_bd_ring.next_to_use;
	reg_ctrl = POINTER_TO_UINT(&dev_data->tx_bd_ring.first_bd[curr_bd_idx].ctrl);

	dev_data->tx_bd_ring.next_to_use = (first_bd_idx + bds_reqd) %
					  dev_conf->tx_bd_count;
	dev_data->tx_bd_ring.free_bds -= bds_reqd;

	if (dev_conf->defer_txd_to_queue) {
		k_sem_give(&(dev_data->tx_bd_ring.ring_sem));
	} else {
		sys_write32(ETH_XLNX_GEM_IXR_TX_COMPLETE_BIT,
			    DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_IER_OFFSET);
	}

	/*
	 * Scatter the contents of the network packet's buffer to
	 * one or more DMA buffers.
	 */
	net_pkt_cursor_init(pkt);
	do {
		/* Calculate the base pointer of the target TX buffer */
		tx_buffer_offs = (void *)(dev_data->first_tx_buffer +
				 (dev_conf->tx_buffer_size * curr_bd_idx));

		/* Copy packet data to DMA buffer */
		net_pkt_read(pkt, (void *)tx_buffer_offs,
			     (tx_data_remaining < dev_conf->tx_buffer_size) ?
			     tx_data_remaining : dev_conf->tx_buffer_size);

		/* Update current BD's control word */
		reg_val = sys_read32(reg_ctrl) & (ETH_XLNX_GEM_TX_BD_WRAP_BIT |
			  ETH_XLNX_GEM_TX_BD_USED_BIT);
		reg_val |= (tx_data_remaining < dev_conf->tx_buffer_size) ?
			   tx_data_remaining : dev_conf->tx_buffer_size;
		sys_write32(reg_val, reg_ctrl);

		if (tx_data_remaining > dev_conf->tx_buffer_size) {
			/* Switch to next BD */
			curr_bd_idx = (curr_bd_idx + 1) % dev_conf->tx_bd_count;
			reg_ctrl = POINTER_TO_UINT(
				&dev_data->tx_bd_ring.first_bd[curr_bd_idx].ctrl);
		}

		tx_data_remaining -= (tx_data_remaining < dev_conf->tx_buffer_size) ?
				     tx_data_remaining : dev_conf->tx_buffer_size;
	} while (tx_data_remaining > 0);

	/* Set the 'last' bit in the current BD's control word */
	reg_val |= ETH_XLNX_GEM_TX_BD_LAST_BIT;

	/*
	 * Clear the 'used' bits of all BDs involved in the current
	 * transmission. In accordance with chapter 16.3.8 of the
	 * Zynq-7000 TRM, the 'used' bits shall be cleared in reverse
	 * order, so that the 'used' bit of the first BD is cleared
	 * last just before the transmission is started. If applicable,
	 * flush all involved TX BDs' buffers from the L1 cache to
	 * regular memory along the way.
	 */
	reg_val &= ~ETH_XLNX_GEM_TX_BD_USED_BIT;
	sys_write32(reg_val, reg_ctrl);
	eth_xlnx_gem_tx_flush_buffer(dev, curr_bd_idx, reg_val & ETH_XLNX_GEM_TX_BD_LEN_MASK);

	while (curr_bd_idx != first_bd_idx) {
		curr_bd_idx = (curr_bd_idx != 0) ? (curr_bd_idx - 1) :
			      (dev_conf->tx_bd_count - 1);
		reg_ctrl = POINTER_TO_UINT(&dev_data->tx_bd_ring.first_bd[curr_bd_idx].ctrl);
		reg_val = sys_read32(reg_ctrl);
		reg_val &= ~ETH_XLNX_GEM_TX_BD_USED_BIT;
		sys_write32(reg_val, reg_ctrl);
		eth_xlnx_gem_tx_flush_buffer(dev, curr_bd_idx,
					     reg_val & ETH_XLNX_GEM_TX_BD_LEN_MASK);
	}

	/* Set the start TX bit in the gem.net_ctrl register */
	reg_val  = sys_read32(DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_NWCTRL_OFFSET);
	reg_val |= ETH_XLNX_GEM_NWCTRL_STARTTX_BIT;
	sys_write32(reg_val, DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_NWCTRL_OFFSET);

#ifdef CONFIG_ETH_XLNX_GEM_TX_ASYNC
	/*
	 * The frame has been copied into this driver's own DMA buffers, so the
	 * packet the caller handed in is no longer referenced and the caller
	 * does not have to wait for the wire.
	 */
	eth_xlnx_gem_tx_unlock(dev);
	return 0;
#else
	/* Block until TX has completed */
	sem_status = k_sem_take(&dev_data->tx_done_sem, K_MSEC(100));
	if (sem_status < 0) {
		dev_data->diag.tx_send_timeouts++;
		LOG_ERR_RATELIMIT_RATE(1000, "%s TX confirmation timed out", dev->name);
#ifdef CONFIG_NET_STATISTICS_ETHERNET
		dev_data->stats.tx_timeout_count++;
#endif
#if defined(CONFIG_ETH_XLNX_GEM_TX_RECLAIM) && !defined(CONFIG_ETH_XLNX_GEM_TX_ASYNC)
		eth_xlnx_gem_tx_timeout_reclaim(dev, first_bd_idx, bds_reqd);
#endif
		eth_xlnx_gem_tx_unlock(dev);
		return -EIO;
	}

	eth_xlnx_gem_tx_unlock(dev);
	return 0;
#endif /* CONFIG_ETH_XLNX_GEM_TX_ASYNC */
}

/**
 * @brief GEM device start function
 * GEM device start function. Clears all status registers and any
 * pending interrupts, enables RX and TX, enables interrupts. If
 * no PHY is managed by the current driver instance, this function
 * also declares the physical link up at the configured nominal
 * link speed.
 *
 * @param dev Pointer to the device data
 * @retval    0 upon successful completion
 */
static int eth_xlnx_gem_start_device(const struct device *dev,
				     struct net_if *iface __unused)
{
	DEVICE_DT_INST_ASSUME_ANY(dev);

	struct eth_xlnx_gem_dev_data *dev_data = DEV_DATA(dev);
	uint32_t reg_val;

	if (dev_data->started) {
		return 0;
	}
	dev_data->started = true;

	/* Disable & clear all the MAC interrupts */
	sys_write32(ETH_XLNX_GEM_IXR_ALL_MASK,
		    DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_IDR_OFFSET);
	sys_write32(ETH_XLNX_GEM_IXR_ALL_MASK,
		    DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_ISR_OFFSET);

	/* Clear RX & TX status registers */
	sys_write32(0xFFFFFFFFU, DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_TXSR_OFFSET);
	sys_write32(0xFFFFFFFFU, DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_RXSR_OFFSET);

	/* RX and TX enable */
	reg_val  = sys_read32(DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_NWCTRL_OFFSET);
	reg_val |= (ETH_XLNX_GEM_NWCTRL_RXEN_BIT | ETH_XLNX_GEM_NWCTRL_TXEN_BIT);
	sys_write32(reg_val, DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_NWCTRL_OFFSET);

	/* Enable all the MAC interrupts */
	sys_write32(ETH_XLNX_GEM_IXR_ALL_MASK,
		    DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_IER_OFFSET);

	LOG_DBG("%s started", dev->name);
	return 0;
}

/**
 * @brief GEM device stop function
 * GEM device stop function. Disables all interrupts, disables
 * RX and TX, clears all status registers. If no PHY is managed
 * by the current driver instance, this function also declares
 * the physical link down.
 *
 * @param dev Pointer to the device data
 * @retval    0 upon successful completion
 */
static int eth_xlnx_gem_stop_device(const struct device *dev,
				    struct net_if *iface __unused)
{
	DEVICE_DT_INST_ASSUME_ANY(dev);

	struct eth_xlnx_gem_dev_data *dev_data = DEV_DATA(dev);
	uint32_t reg_val;

	if (!dev_data->started) {
		return 0;
	}
	dev_data->started = false;

	/* RX and TX disable */
	reg_val  = sys_read32(DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_NWCTRL_OFFSET);
	reg_val &= (~(ETH_XLNX_GEM_NWCTRL_RXEN_BIT | ETH_XLNX_GEM_NWCTRL_TXEN_BIT));
	sys_write32(reg_val, DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_NWCTRL_OFFSET);

	/* Disable & clear all the MAC interrupts */
	sys_write32(ETH_XLNX_GEM_IXR_ALL_MASK,
		    DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_IDR_OFFSET);
	sys_write32(ETH_XLNX_GEM_IXR_ALL_MASK,
		    DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_ISR_OFFSET);

	/* Clear RX & TX status registers */
	sys_write32(0xFFFFFFFFU, DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_TXSR_OFFSET);
	sys_write32(0xFFFFFFFFU, DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_RXSR_OFFSET);

	LOG_DBG("%s stopped", dev->name);
	return 0;
}

/**
 * @brief GEM capability request function
 * Returns the capabilities of the GEM controller as an enumeration.
 * All of the data returned is derived from the device configuration
 * of the current GEM device instance.
 *
 * @param dev Pointer to the device data
 * @return Enumeration containing the current GEM device's capabilities
 */
static enum ethernet_hw_caps eth_xlnx_gem_get_capabilities(
	const struct device *dev,
	struct net_if *iface __unused)
{
	DEVICE_DT_INST_ASSUME_ANY(dev);

	const struct eth_xlnx_gem_dev_cfg *dev_conf = DEV_CFG(dev);
	enum ethernet_hw_caps caps = (enum ethernet_hw_caps)0;

	caps |= ETHERNET_LINK_1000BASE |
		ETHERNET_LINK_100BASE |
		ETHERNET_LINK_10BASE;

	if (!dev_conf->disable_rx_chksum_offload) {
		caps |= ETHERNET_HW_RX_CHKSUM_OFFLOAD;
	}

	if (!dev_conf->disable_tx_chksum_offload) {
		caps |= ETHERNET_HW_TX_CHKSUM_OFFLOAD;
	}

	caps |= ETHERNET_PROMISC_MODE | ETHERNET_HW_FILTERING;

	return caps;
}

/**
 * @brief Returns a pointer to the associated PHY device
 * @param dev Parent GEM device of the requested PHY device
 * @return Pointer to the associated PHY device
 */
static const struct device *eth_xlnx_gem_get_phy(const struct device *dev,
						 struct net_if *iface __unused)
{
	DEVICE_DT_INST_ASSUME_ANY(dev);

	const struct eth_xlnx_gem_dev_cfg *dev_conf = DEV_CFG(dev);

	return dev_conf->phy_dev;
}

/**
 * @brief GEM hardware configuration data request function
 * Returns hardware configuration details of the specified device
 * instance. Multiple hardware configuration items can be queried
 * depending on the type parameter. The range of configuration items
 * that can be queried is specified by the Ethernet subsystem.
 * The queried configuration data is returned via a struct which can
 * accommodate for all supported configuration items, to which the
 * caller must provide a valid pointer.
 * Currently only supports querying the RX and TX hardware checksum
 * capabilities of the specified device instance.
 *
 * @param dev Pointer to the device data
 * @param type The hardware configuration item to be queried
 * @param config Pointer to the struct into which the queried
 *               configuration data is written.
 * @return 0 if the specified configuration item was successfully
 *         queried, -ENOTSUP if the specified configuration item
 *         is not supported by this function.
 */
static int eth_xlnx_gem_get_config(const struct device *dev,
				   struct net_if *iface __unused,
				   enum ethernet_config_type type,
				   struct ethernet_config *config)
{
	DEVICE_DT_INST_ASSUME_ANY(dev);

	const struct eth_xlnx_gem_dev_cfg *dev_conf = DEV_CFG(dev);

	switch (type) {
	case ETHERNET_CONFIG_TYPE_RX_CHECKSUM_SUPPORT:
		if (!dev_conf->disable_rx_chksum_offload) {
			config->chksum_support = ETHERNET_CHECKSUM_SUPPORT_IPV4_HEADER |
						 ETHERNET_CHECKSUM_SUPPORT_IPV4_TCP |
						 ETHERNET_CHECKSUM_SUPPORT_IPV4_UDP |
						 ETHERNET_CHECKSUM_SUPPORT_IPV6_TCP |
						 ETHERNET_CHECKSUM_SUPPORT_IPV6_UDP;
		} else {
			config->chksum_support = ETHERNET_CHECKSUM_SUPPORT_NONE;
		}
		return 0;
	case ETHERNET_CONFIG_TYPE_TX_CHECKSUM_SUPPORT:
		if (!dev_conf->disable_tx_chksum_offload) {
			config->chksum_support = ETHERNET_CHECKSUM_SUPPORT_IPV4_HEADER |
						 ETHERNET_CHECKSUM_SUPPORT_IPV4_TCP |
						 ETHERNET_CHECKSUM_SUPPORT_IPV4_UDP |
						 ETHERNET_CHECKSUM_SUPPORT_IPV6_TCP |
						 ETHERNET_CHECKSUM_SUPPORT_IPV6_UDP;
		} else {
			config->chksum_support = ETHERNET_CHECKSUM_SUPPORT_NONE;
		}
		return 0;
	default:
		return -ENOTSUP;
	};
}

/**
 * @brief GEM hardware configuration data set function
 * Modifies hardware configuration details of the specified device
 * instance. Multiple hardware configuration items can be addressed
 * depending on the type parameter. Currently supports setting the
 * controller's MAC address and enabling/disabling promiscuous mode
 * if this is enabled at the system level.
 *
 * @param dev Pointer to the device data
 * @param type The hardware configuration item to be modified
 * @param config Pointer to the struct containing the configuration
 *               data to be applied.
 * @return 0 if the specified configuration item was successfully
 *         modified, -ENOTSUP if the specified configuration item
 *         is not supported by this function.
 */
static int eth_xlnx_gem_set_config(const struct device *dev,
				   struct net_if *iface __unused,
				   enum ethernet_config_type type,
				   const struct ethernet_config *config)
{
	DEVICE_DT_INST_ASSUME_ANY(dev);

	struct eth_xlnx_gem_dev_data *dev_data = DEV_DATA(dev);

	switch (type) {
#ifdef CONFIG_NET_PROMISCUOUS_MODE
	case ETHERNET_CONFIG_TYPE_PROMISC_MODE: {
		k_spinlock_key_t key = k_spin_lock(&dev_data->nwcfg_lock);
		uint32_t reg_val = sys_read32(DEVICE_MMIO_NAMED_GET(dev, mac) +
					      ETH_XLNX_GEM_NWCFG_OFFSET);

		if (config->promisc_mode) {
			reg_val |= ETH_XLNX_GEM_NWCFG_COPYALLEN_BIT;
		} else {
			reg_val &= ~ETH_XLNX_GEM_NWCFG_COPYALLEN_BIT;
		}
		sys_write32(reg_val, DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_NWCFG_OFFSET);
		k_spin_unlock(&dev_data->nwcfg_lock, key);
		break;
	}
#endif
	case ETHERNET_CONFIG_TYPE_FILTER:
		return eth_xlnx_gem_set_multicast_filter(dev, &config->filter);
	case ETHERNET_CONFIG_TYPE_MAC_ADDRESS:
		memcpy(dev_data->mac_addr, config->mac_address.addr, sizeof(dev_data->mac_addr));
		eth_xlnx_gem_set_mac_address(dev);
		break;
	default:
		return -ENOTSUP;
	};

	return 0;
}

#ifdef CONFIG_NET_STATISTICS_ETHERNET
/**
 * @brief GEM statistics data request function
 * Returns a pointer to the statistics data of the current GEM controller.
 *
 * @param dev Pointer to the device data
 * @return Pointer to the current GEM device's statistics data
 */
static struct net_stats_eth *eth_xlnx_gem_get_stats(const struct device *dev,
						    struct net_if *iface __unused)
{
	DEVICE_DT_INST_ASSUME_ANY(dev);

	struct eth_xlnx_gem_dev_data *dev_data = DEV_DATA(dev);

#ifdef CONFIG_NET_STATISTICS_ETHERNET_VENDOR
	eth_xlnx_gem_refresh_vendor_stats(dev);
#endif
	return &dev_data->stats;
}
#endif

#ifdef CONFIG_NET_STATISTICS_ETHERNET_VENDOR
/**
 * @brief Publishes the driver's counters as vendor statistics.
 * Copies the diagnostic counters into the vendor statistics array of the
 * current controller, whose keys are declared alongside the device's run-time
 * data. Called whenever the network statistics of the interface are read.
 *
 * @param dev Pointer to the device data
 */
static void eth_xlnx_gem_refresh_vendor_stats(const struct device *dev)
{
	struct eth_xlnx_gem_dev_data *dev_data = DEV_DATA(dev);
	struct net_stats_eth_vendor *vendor = dev_data->stats.vendor;
	const uint32_t values[] = {
		dev_data->diag.rx_overruns,
		dev_data->diag.rx_buffer_not_available,
		dev_data->diag.rx_queue_resets,
		dev_data->diag.rx_reset_discards,
		dev_data->diag.tx_send_timeouts,
		dev_data->diag.tx_age_reclaims,
		dev_data->diag.tx_ring_full,
	};

	if (vendor == NULL) {
		return;
	}

	for (size_t i = 0U; i < ARRAY_SIZE(values) && vendor[i].key != NULL; i++) {
		vendor[i].value = values[i];
	}
}
#endif /* CONFIG_NET_STATISTICS_ETHERNET_VENDOR */

int eth_xlnx_gem_stats_get(const struct device *dev, struct eth_xlnx_gem_stats *stats)
{
	if (dev == NULL || stats == NULL) {
		return -EINVAL;
	}

	if (dev->api != (const void *)&eth_xlnx_gem_apis) {
		return -ENOTSUP;
	}

	*stats = DEV_DATA(dev)->diag;
	return 0;
}

/**
 * @brief GEM Hardware reset function
 * Resets the current GEM device. Called from within the device
 * initialization function.
 *
 * @param dev Pointer to the device data
 */
static void eth_xlnx_gem_reset_hw(const struct device *dev)
{
	struct eth_xlnx_gem_dev_data *dev_data = DEV_DATA(dev);
	uint32_t nwctrl;

	/*
	 * Controller reset sequence as described in the Zynq-7000 TRM,
	 * chapter 16.3.1.
	 */

	/*
	 * Prepare the NWCTRL register, preserve the MDEN bit
	 * If MDIO is active, the separate MDIO driver will have already set this.
	 */
	nwctrl = sys_read32(DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_NWCTRL_OFFSET);
	nwctrl &= ETH_XLNX_GEM_NWCTRL_MDEN_BIT;
	nwctrl |= ETH_XLNX_GEM_NWCTRL_STATCLR_BIT; /* clear statistics counters */
	sys_write32(nwctrl, DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_NWCTRL_OFFSET);

	/* Clear the RX/TX status registers */
	sys_write32(ETH_XLNX_GEM_TXSRCLR_MASK,
		    DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_TXSR_OFFSET);
	sys_write32(ETH_XLNX_GEM_RXSRCLR_MASK,
		    DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_RXSR_OFFSET);

	/* Disable all interrupts */
	sys_write32(ETH_XLNX_GEM_IDRCLR_MASK,
		    DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_IDR_OFFSET);

	/* Clear the buffer queues */
	sys_write32(0x00000000,
		    DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_RXQBASE_OFFSET);
	sys_write32(0x00000000,
		    DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_TXQBASE_OFFSET);
	/*
	 * The unicast and multicast hash filters share these registers.
	 * Preserve entries installed before this driver starts, while resetting
	 * the run-time multicast reference state deterministically.
	 */
	dev_data->hash_baseline[0] =
		sys_read32(DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_HASHL_OFFSET);
	dev_data->hash_baseline[1] =
		sys_read32(DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_HASHH_OFFSET);
	memset(dev_data->mcast_hash_refcnt, 0, sizeof(dev_data->mcast_hash_refcnt));
	memset(dev_data->mcast_filter, 0, sizeof(dev_data->mcast_filter));
	dev_data->mcast_hash_active = 0U;

#ifdef CONFIG_SOC_XILINX_ZYNQMP
	sys_write32(0x00000000,
		    DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_RX1QBASEL_OFFSET);
	sys_write32(0x00000000,
		    DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_RX1QBASEH_OFFSET);
	sys_write32(0x00000000,
		    DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_TX1QBASEL_OFFSET);
	sys_write32(0x00000000,
		    DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_TX1QBASEH_OFFSET);
#endif
}

/**
 * @brief GEM clock configuration function
 * Calculates the pre-scalers for the TX clock to match the current
 * (if an associated PHY is managed) or nominal link speed. Called
 * from within the device initialization function.
 *
 * @param dev Pointer to the device data
 * @param state pointer to the current PHY link state data
 */
static void eth_xlnx_gem_configure_clocks(const struct device *dev,
					  struct phy_link_state *state)
{
	/*
	 * Clock source configuration for the respective GEM as described
	 * in the Zynq-7000 TRM, chapter 16.3.3, is not tackled here. This
	 * is performed by the PS7Init code. Only the DIVISOR and DIVISOR1
	 * values for the respective GEM's TX clock are calculated here.
	 */

	const struct eth_xlnx_gem_dev_cfg *dev_conf = DEV_CFG(dev);

	uint32_t div0;
	uint32_t div1;
	uint32_t target = 2500000; /* default prevents 'may be uninitialized' warning */
	uint32_t tmp;
	uint32_t clk_ctrl_reg;

	if (PHY_LINK_IS_SPEED_1000M(state->speed)) {
		target = 125000000; /* Target frequency: 125 MHz */
	} else if (PHY_LINK_IS_SPEED_100M(state->speed)) {
		target = 25000000;  /* Target frequency: 25 MHz */
	} else {
		target = 2500000;   /* Target frequency: 2.5 MHz */
	}

	/*
	 * Calculate the divisors for the target frequency.
	 * The frequency of the PLL to which the divisors shall be applied are
	 * provided in the respective GEM's device tree data.
	 */
	for (div0 = 1; div0 < 64; div0++) {
		for (div1 = 1; div1 < 64; div1++) {
			tmp = ((dev_conf->pll_clock_frequency / div0) / div1);
			if (tmp >= (target - 10) && tmp <= (target + 10)) {
				break;
			}
		}
		if (tmp >= (target - 10) && tmp <= (target + 10)) {
			break;
		}
	}

#if defined(CONFIG_SOC_XILINX_ZYNQMP)
	/*
	 * ZynqMP register crl_apb.GEMx_REF_CTRL:
	 * RX_CLKACT bit [26]
	 * CLKACT bit [25]
	 * div0 bits [13..8], div1 bits [21..16]
	 * Unlock CRL_APB write access if the write protect bit
	 * is currently set, restore it afterwards.
	 */
	clk_ctrl_reg  = sys_read32(DEVICE_MMIO_NAMED_GET(dev, clkc));
	clk_ctrl_reg &= ~((ETH_XLNX_CRL_APB_GEMX_REF_CTRL_DIVISOR_MASK <<
			ETH_XLNX_CRL_APB_GEMX_REF_CTRL_DIVISOR0_SHIFT) |
			(ETH_XLNX_CRL_APB_GEMX_REF_CTRL_DIVISOR_MASK <<
			ETH_XLNX_CRL_APB_GEMX_REF_CTRL_DIVISOR1_SHIFT));
	clk_ctrl_reg |=	((div0 & ETH_XLNX_CRL_APB_GEMX_REF_CTRL_DIVISOR_MASK) <<
			ETH_XLNX_CRL_APB_GEMX_REF_CTRL_DIVISOR0_SHIFT) |
			((div1 & ETH_XLNX_CRL_APB_GEMX_REF_CTRL_DIVISOR_MASK) <<
			ETH_XLNX_CRL_APB_GEMX_REF_CTRL_DIVISOR1_SHIFT);
	clk_ctrl_reg |=	ETH_XLNX_CRL_APB_GEMX_REF_CTRL_RX_CLKACT_BIT |
			ETH_XLNX_CRL_APB_GEMX_REF_CTRL_CLKACT_BIT;

	/*
	 * Unlock CRL_APB write access if the write protect bit
	 * is currently set, restore it afterwards.
	 */
	tmp = sys_read32(ETH_XLNX_CRL_APB_WPROT_REGISTER_ADDRESS);
	if ((tmp & ETH_XLNX_CRL_APB_WPROT_BIT) > 0) {
		sys_write32((tmp & ~ETH_XLNX_CRL_APB_WPROT_BIT),
			    ETH_XLNX_CRL_APB_WPROT_REGISTER_ADDRESS);
	}
	sys_write32(clk_ctrl_reg, DEVICE_MMIO_NAMED_GET(dev, clkc));
	if ((tmp & ETH_XLNX_CRL_APB_WPROT_BIT) > 0) {
		sys_write32(tmp, ETH_XLNX_CRL_APB_WPROT_REGISTER_ADDRESS);
	}
# elif defined(CONFIG_SOC_FAMILY_XILINX_ZYNQ7000)
	clk_ctrl_reg  = sys_read32(DEVICE_MMIO_NAMED_GET(dev, clkc));
	clk_ctrl_reg &= ~((ETH_XLNX_SLCR_GEMX_CLK_CTRL_DIVISOR_MASK <<
			ETH_XLNX_SLCR_GEMX_CLK_CTRL_DIVISOR0_SHIFT) |
			(ETH_XLNX_SLCR_GEMX_CLK_CTRL_DIVISOR_MASK <<
			ETH_XLNX_SLCR_GEMX_CLK_CTRL_DIVISOR1_SHIFT));
	clk_ctrl_reg |= ((div0 & ETH_XLNX_SLCR_GEMX_CLK_CTRL_DIVISOR_MASK) <<
			ETH_XLNX_SLCR_GEMX_CLK_CTRL_DIVISOR0_SHIFT) |
			((div1 & ETH_XLNX_SLCR_GEMX_CLK_CTRL_DIVISOR_MASK) <<
			ETH_XLNX_SLCR_GEMX_CLK_CTRL_DIVISOR1_SHIFT);

	sys_write32(clk_ctrl_reg, DEVICE_MMIO_NAMED_GET(dev, clkc));
#endif /* CONFIG_SOC_XILINX_ZYNQMP / CONFIG_SOC_FAMILY_XILINX_ZYNQ7000 */

	LOG_DBG("%s set clock dividers div0/1 %u/%u for target "
		"frequency %u Hz", dev->name, div0, div1, target);
}

/**
 * @brief GEM initial Network Configuration Register setup function
 * Writes the contents of the current GEM device's Network Configuration
 * Register (NWCFG / gem.net_cfg). Called from within the device
 * initialization function. Implementation differs depending on whether
 * the current target is a Zynq-7000 or a ZynqMP.
 *
 * @param dev Pointer to the device data
 */
static void eth_xlnx_gem_set_initial_nwcfg(const struct device *dev)
{
	const struct eth_xlnx_gem_dev_cfg *dev_conf = DEV_CFG(dev);
	uint32_t reg_val = sys_read32(DEVICE_MMIO_NAMED_GET(dev, mac) +
				      ETH_XLNX_GEM_NWCFG_OFFSET);
	uint32_t design_cfg5_reg_val;

	/*
	 * Don't touch the MDIO clock divider, if MDIO is active, the separate MDIO
	 * driver will have already set this.
	 */
	reg_val &= (ETH_XLNX_GEM_NWCFG_MDC_MASK << ETH_XLNX_GEM_NWCFG_MDC_SHIFT);

	if (dev_conf->ignore_ipg_rxer) {
		/* [30]     ignore IPG rx_er */
		reg_val |= ETH_XLNX_GEM_NWCFG_IGNIPGRXERR_BIT;
	}
	if (dev_conf->disable_reject_nsp) {
		/* [29]     disable rejection of non-standard preamble */
		reg_val |= ETH_XLNX_GEM_NWCFG_BADPREAMBEN_BIT;
	}
	if (dev_conf->enable_ipg_stretch) {
		/* [28]     enable IPG stretch */
		reg_val |= ETH_XLNX_GEM_NWCFG_IPG_STRETCH_BIT;
	}
	if (dev_conf->enable_sgmii_mode) {
		/* [27]     SGMII mode enable */
		reg_val |= ETH_XLNX_GEM_NWCFG_SGMIIEN_BIT;
	}
	if (dev_conf->disable_reject_fcs_crc_errors) {
		/* [26]     disable rejection of FCS/CRC errors */
		reg_val |= ETH_XLNX_GEM_NWCFG_FCSIGNORE_BIT;
	}
	if (dev_conf->enable_rx_halfdup_while_tx) {
		/* [25]     RX half duplex while TX enable */
		reg_val |= ETH_XLNX_GEM_NWCFG_HDRXEN_BIT;
	}
	if (!dev_conf->disable_rx_chksum_offload) {
		/* [24]     enable RX IP/TCP/UDP checksum offload */
		reg_val |= ETH_XLNX_GEM_NWCFG_RXCHKSUMEN_BIT;
	}
	if (dev_conf->disable_pause_copy) {
		/* [23]     Do not copy pause Frames to memory */
		reg_val |= ETH_XLNX_GEM_NWCFG_PAUSECOPYDI_BIT;
	}
	/* [22..21] Data bus width -> obtain from design_cfg5 register */
	design_cfg5_reg_val = sys_read32(DEVICE_MMIO_NAMED_GET(dev, mac) +
					 ETH_XLNX_GEM_DESIGN_CFG5_OFFSET);
	design_cfg5_reg_val >>= ETH_XLNX_GEM_DESIGN_CFG5_DBUSW_SHIFT;
	design_cfg5_reg_val &= ETH_XLNX_GEM_NWCFG_DBUSW_MASK;
	reg_val |= (design_cfg5_reg_val << ETH_XLNX_GEM_NWCFG_DBUSW_SHIFT);
	/* [20..18] MDC clock divider -> managed by the MDIO driver */
	if (dev_conf->discard_rx_fcs) {
		/* [17]     Discard FCS from received frames */
		reg_val |= ETH_XLNX_GEM_NWCFG_FCSREM_BIT;
	}
	if (dev_conf->discard_rx_length_errors) {
		/* [16]     RX length error discard */
		reg_val |= ETH_XLNX_GEM_NWCFG_LENGTHERRDSCRD_BIT;
	}
	/* [15..14] RX buffer offset */
	reg_val |= (((uint32_t)dev_conf->hw_rx_buffer_offset &
		   ETH_XLNX_GEM_NWCFG_RXOFFS_MASK) <<
		   ETH_XLNX_GEM_NWCFG_RXOFFS_SHIFT);
	if (dev_conf->enable_pause) {
		/* [13]     Enable pause TX */
		reg_val |= ETH_XLNX_GEM_NWCFG_PAUSEEN_BIT;
	}
	if (dev_conf->enable_tbi) {
		/* [11]     enable TBI instead of GMII/MII */
		reg_val |= ETH_XLNX_GEM_NWCFG_TBIINSTEAD_BIT;
	}
	if (dev_conf->ext_addr_match) {
		/* [09]     External address match enable */
		reg_val |= ETH_XLNX_GEM_NWCFG_EXTADDRMATCHEN_BIT;
	}
	if (dev_conf->enable_1536_frames) {
		/* [08]     Enable 1536 byte frames reception */
		reg_val |= ETH_XLNX_GEM_NWCFG_1536RXEN_BIT;
	}
	if (dev_conf->enable_ucast_hash) {
		/* [07]     Receive unicast hash frames */
		reg_val |= ETH_XLNX_GEM_NWCFG_UCASTHASHEN_BIT;
	}
	if (dev_conf->enable_mcast_hash) {
		/* [06]     Receive multicast hash frames */
		reg_val |= ETH_XLNX_GEM_NWCFG_MCASTHASHEN_BIT;
	}
	if (dev_conf->disable_bcast) {
		/* [05]     Do not receive broadcast frames */
		reg_val |= ETH_XLNX_GEM_NWCFG_BCASTDIS_BIT;
	}
	if (dev_conf->discard_non_vlan) {
		/* [02]     Receive only VLAN frames */
		reg_val |= ETH_XLNX_GEM_NWCFG_NVLANDISC_BIT;
	}
	if (dev_conf->enable_fdx) {
		/* [01]     enable Full duplex */
		reg_val |= ETH_XLNX_GEM_NWCFG_FDEN_BIT;
	}

	/* Write the assembled register contents to gem.net_cfg */
	sys_write32(reg_val, DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_NWCFG_OFFSET);
}

/**
 * @brief GEM Network Configuration Register link speed update function
 * Updates only the link speed-related bits of the Network Configuration
 * register. This is called from within #eth_xlnx_gem_poll_phy.
 *
 * @param dev Pointer to the device data
 * @param state pointer to the current PHY link state data
 */
static void eth_xlnx_gem_set_nwcfg_link_speed(const struct device *dev,
					      struct phy_link_state *state)
{
	struct eth_xlnx_gem_dev_data *dev_data = DEV_DATA(dev);
	k_spinlock_key_t key = k_spin_lock(&dev_data->nwcfg_lock);
	uint32_t reg_val;

	/*
	 * Read the current gem.net_cfg register, mask out the link speed
	 * and duplex related bits. Replace their contents with those
	 * matching the current PHY state.
	 */
	reg_val  = sys_read32(DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_NWCFG_OFFSET);
	reg_val &= ~(ETH_XLNX_GEM_NWCFG_1000_BIT |
		     ETH_XLNX_GEM_NWCFG_100_BIT |
		     ETH_XLNX_GEM_NWCFG_FDEN_BIT);

	/* No bits to set for 10 Mbps. 100 Mbps and 1 Gbps set one bit each. */
	if (PHY_LINK_IS_SPEED_100M(state->speed)) {
		reg_val |= ETH_XLNX_GEM_NWCFG_100_BIT;
	} else if (PHY_LINK_IS_SPEED_1000M(state->speed)) {
		reg_val |= ETH_XLNX_GEM_NWCFG_1000_BIT;
	} else {
		if (!PHY_LINK_IS_SPEED_10M(state->speed)) {
			LOG_ERR_RATELIMIT_RATE(
				1000, "%s unexpected link speed instead of expected 10MBps",
				dev->name);
		}
	}
	/* Set FDEN bit for full-duplex operation */
	if (PHY_LINK_IS_FULL_DUPLEX(state->speed)) {
		reg_val |= ETH_XLNX_GEM_NWCFG_FDEN_BIT;
	}

	/* Write the assembled register contents to gem.net_cfg */
	sys_write32(reg_val, DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_NWCFG_OFFSET);
	k_spin_unlock(&dev_data->nwcfg_lock, key);
}

/**
 * @brief Calculate the GEM hash index for an Ethernet MAC address.
 *
 * Each of the six hash bits is the XOR of every sixth bit in the 48-bit
 * address, starting with bit zero as the least-significant bit of the first
 * octet.
 */
static uint8_t eth_xlnx_gem_get_hash_index(const struct net_eth_addr *mac)
{
	uint8_t hash = 0U;

	for (uint8_t bit = 0U; bit < 48U; bit++) {
		if ((mac->addr[bit / 8U] & BIT(bit % 8U)) != 0U) {
			hash ^= BIT(bit % 6U);
		}
	}

	return hash;
}

/**
 * @brief Add or remove a destination multicast MAC hash entry.
 *
 * @retval 0 The filter was updated.
 * @retval -ENOENT An unset was requested for an address that is not present.
 * @retval -ENOSPC The fixed exact-address membership table is full.
 * @retval -ENOTSUP The filter is not a destination multicast address.
 * @retval -EOVERFLOW The exact address reference count is saturated.
 */
static int eth_xlnx_gem_set_multicast_filter(const struct device *dev,
					     const struct ethernet_filter *filter)
{
	const struct eth_xlnx_gem_dev_cfg *dev_conf = dev->config;
	struct eth_xlnx_gem_dev_data *dev_data = dev->data;
	struct net_eth_addr *mac = (struct net_eth_addr *)&filter->mac_address;
	uint32_t hash_offset;
	uint32_t hash_mask;
	uint32_t reg_val;
	uint8_t hash;
	int filter_slot = -1;
	int free_slot = -1;
	k_spinlock_key_t key;

	if (filter->type != ETHERNET_FILTER_TYPE_DST_MAC_ADDRESS ||
	    !net_eth_is_addr_multicast(mac) || net_eth_is_addr_broadcast(mac)) {
		return -ENOTSUP;
	}

	hash = eth_xlnx_gem_get_hash_index(mac);
	hash_offset = hash < 32U ? ETH_XLNX_GEM_HASHL_OFFSET : ETH_XLNX_GEM_HASHH_OFFSET;
	hash_mask = BIT(hash % 32U);

	key = k_spin_lock(&dev_data->nwcfg_lock);

	/*
	 * Track exact addresses as well as hardware buckets. Exact membership
	 * prevents an unset for a never-added colliding address from consuming
	 * another address's bucket reference.
	 */
	for (size_t i = 0U; i < ARRAY_SIZE(dev_data->mcast_filter); i++) {
		if (dev_data->mcast_filter[i].refcnt == 0U) {
			if (free_slot < 0) {
				free_slot = (int)i;
			}
		} else if (memcmp(dev_data->mcast_filter[i].mac_addr, mac->addr,
				  sizeof(dev_data->mcast_filter[i].mac_addr)) == 0) {
			filter_slot = (int)i;
			break;
		}
	}

	if (filter->set) {
		if (filter_slot >= 0) {
			if (dev_data->mcast_filter[filter_slot].refcnt == UINT16_MAX) {
				k_spin_unlock(&dev_data->nwcfg_lock, key);
				return -EOVERFLOW;
			}

			dev_data->mcast_filter[filter_slot].refcnt++;
		} else {
			if (free_slot < 0) {
				k_spin_unlock(&dev_data->nwcfg_lock, key);
				return -ENOSPC;
			}

			memcpy(dev_data->mcast_filter[free_slot].mac_addr, mac->addr,
			       sizeof(dev_data->mcast_filter[free_slot].mac_addr));
			dev_data->mcast_filter[free_slot].refcnt = 1U;

			if (dev_data->mcast_hash_refcnt[hash]++ == 0U) {
				reg_val = sys_read32(DEVICE_MMIO_NAMED_GET(dev, mac) + hash_offset);
				sys_write32(reg_val | hash_mask,
					    DEVICE_MMIO_NAMED_GET(dev, mac) + hash_offset);
				dev_data->mcast_hash_active++;
			}
		}

		reg_val = sys_read32(DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_NWCFG_OFFSET);
		sys_write32(reg_val | ETH_XLNX_GEM_NWCFG_MCASTHASHEN_BIT,
			    DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_NWCFG_OFFSET);
	} else {
		if (filter_slot < 0) {
			k_spin_unlock(&dev_data->nwcfg_lock, key);
			return -ENOENT;
		}

		if (--dev_data->mcast_filter[filter_slot].refcnt == 0U) {
			dev_data->mcast_hash_refcnt[hash]--;

			if (dev_data->mcast_hash_refcnt[hash] == 0U) {
				reg_val = sys_read32(DEVICE_MMIO_NAMED_GET(dev, mac) + hash_offset);
				reg_val &= ~hash_mask;
				reg_val |= dev_data->hash_baseline[hash / 32U] & hash_mask;
				sys_write32(reg_val, DEVICE_MMIO_NAMED_GET(dev, mac) + hash_offset);
				dev_data->mcast_hash_active--;

				if (dev_data->mcast_hash_active == 0U &&
				    !dev_conf->enable_mcast_hash) {
					reg_val = sys_read32(DEVICE_MMIO_NAMED_GET(dev, mac) +
							     ETH_XLNX_GEM_NWCFG_OFFSET);
					reg_val &= ~ETH_XLNX_GEM_NWCFG_MCASTHASHEN_BIT;
					sys_write32(reg_val, DEVICE_MMIO_NAMED_GET(dev, mac) +
								    ETH_XLNX_GEM_NWCFG_OFFSET);
				}
			}
		}
	}

	k_spin_unlock(&dev_data->nwcfg_lock, key);
	return 0;
}

/**
 * @brief GEM MAC address setup function
 * Acquires the MAC address to be assigned to the current GEM device
 * from the device configuration data which in turn acquires it from
 * the device tree data, then writes it to the gem.spec_addr1_bot/LADDR1L
 * and gem.spec_addr1_top/LADDR1H registers. Called from within the device
 * initialization function.
 *
 * @param dev Pointer to the device data
 */
static void eth_xlnx_gem_set_mac_address(const struct device *dev)
{
	struct eth_xlnx_gem_dev_data *dev_data = DEV_DATA(dev);
	uint32_t regval_top;
	uint32_t regval_bot;

	regval_bot  = (dev_data->mac_addr[0] & 0xFF);
	regval_bot |= (dev_data->mac_addr[1] & 0xFF) << 8;
	regval_bot |= (dev_data->mac_addr[2] & 0xFF) << 16;
	regval_bot |= (dev_data->mac_addr[3] & 0xFF) << 24;

	regval_top  = (dev_data->mac_addr[4] & 0xFF);
	regval_top |= (dev_data->mac_addr[5] & 0xFF) << 8;

	sys_write32(regval_bot, DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_LADDR1L_OFFSET);
	sys_write32(regval_top, DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_LADDR1H_OFFSET);

	LOG_DBG("%s MAC %02X:%02X:%02X:%02X:%02X:%02X",
		dev->name,
		dev_data->mac_addr[0],
		dev_data->mac_addr[1],
		dev_data->mac_addr[2],
		dev_data->mac_addr[3],
		dev_data->mac_addr[4],
		dev_data->mac_addr[5]);
}

/**
 * @brief GEM initial DMA Control Register setup function
 * Writes the contents of the current GEM device's DMA Control Register
 * (DMACR / gem.dma_cfg). Called from within the device initialization
 * function.
 *
 * @param dev Pointer to the device data
 */
static void eth_xlnx_gem_set_initial_dmacr(const struct device *dev)
{
	const struct eth_xlnx_gem_dev_cfg *dev_conf = DEV_CFG(dev);
	uint32_t reg_val = 0;

	/*
	 * gem.dma_cfg register bit (field) definitions:
	 * comp. Zynq-7000 TRM, p. 1278 ff.
	 */

	if (dev_conf->disc_rx_ahb_unavail) {
		/* [24] Discard RX packet when AHB unavailable */
		reg_val |= ETH_XLNX_GEM_DMACR_DISCNOAHB_BIT;
	}
	/*
	 * [23..16] DMA RX buffer size in AHB system memory
	 *    e.g.: 0x02 = 128, 0x18 = 1536, 0xA0 = 10240
	 */
	reg_val |= (((dev_conf->rx_buffer_size / 64) &
		   ETH_XLNX_GEM_DMACR_RX_BUF_MASK) <<
		   ETH_XLNX_GEM_DMACR_RX_BUF_SHIFT);
	if (!dev_conf->disable_tx_chksum_offload) {
		/* [11] TX TCP/UDP/IP checksum offload to GEM */
		reg_val |= ETH_XLNX_GEM_DMACR_TCP_CHKSUM_BIT;
	}
	if (dev_conf->tx_buffer_size_full) {
		/* [10] TX buffer memory size select */
		reg_val |= ETH_XLNX_GEM_DMACR_TX_SIZE_BIT;
	}
	/*
	 * [09..08] RX packet buffer memory size select
	 *          0 = 1kB, 1 = 2kB, 2 = 4kB, 3 = 8kB
	 */
	reg_val |= (((uint32_t)dev_conf->hw_rx_buffer_size <<
		   ETH_XLNX_GEM_DMACR_RX_SIZE_SHIFT) &
		   ETH_XLNX_GEM_DMACR_RX_SIZE_MASK);
	if (dev_conf->enable_ahb_packet_endian_swap) {
		/* [07] AHB packet data endian swap enable */
		reg_val |= ETH_XLNX_GEM_DMACR_ENDIAN_BIT;
	}
	if (dev_conf->enable_ahb_md_endian_swap) {
		/* [06] AHB mgmt descriptor endian swap enable */
		reg_val |= ETH_XLNX_GEM_DMACR_DESCR_ENDIAN_BIT;
	}
	/*
	 * [04..00] AHB fixed burst length for DMA ops.
	 *          00001 = single AHB bursts,
	 *          001xx = attempt to use INCR4  bursts,
	 *          01xxx = attempt to use INCR8  bursts,
	 *          1xxxx = attempt to use INCR16 bursts
	 */
	reg_val |= ((uint32_t)dev_conf->ahb_burst_length &
		   ETH_XLNX_GEM_DMACR_AHB_BURST_LENGTH_MASK);

	/* Write the assembled register contents */
	sys_write32(reg_val, DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_DMACR_OFFSET);
}

/**
 * @brief GEM DMA memory area setup function
 * Sets up the DMA memory area to be used by the current GEM device.
 * Called from within the device initialization function or from within
 * the context of the PHY status polling delayed work handler.
 *
 * @param dev Pointer to the device data
 */
static void eth_xlnx_gem_configure_buffers(const struct device *dev)
{
	const struct eth_xlnx_gem_dev_cfg *dev_conf = DEV_CFG(dev);
	struct eth_xlnx_gem_dev_data *dev_data = DEV_DATA(dev);
	struct eth_xlnx_gem_bd *bdptr;
	uint32_t buf_iter;

	/* Initial configuration of the RX/TX BD rings */
	DT_INST_FOREACH_STATUS_OKAY(ETH_XLNX_GEM_INIT_BD_RING)

	/*
	 * Set initial RX BD data -> comp. Zynq-7000 TRM, Chapter 16.3.5,
	 * "Receive Buffer Descriptor List". For RX BDs, the 'used' and
	 * 'wrap' bits are located at [1:0] in the address word. The 'used'
	 * bit must be cleared for all BDs, indicating that the controller
	 * can place packet data in the associated buffer. In the last BD,
	 * the 'wrap' bit must be set.
	 */
	bdptr = dev_data->rx_bd_ring.first_bd;

	for (buf_iter = 0; buf_iter < (dev_conf->rx_bd_count - 1); buf_iter++) {
		uint32_t addr = (uint32_t)POINTER_TO_UINT(dev_data->first_rx_buffer) +
				(buf_iter * dev_conf->rx_buffer_size);
		/* Clear 'used' bit -> BD is owned by the controller */
		bdptr->addr = addr & ~(ETH_XLNX_GEM_RX_BD_USED_BIT | ETH_XLNX_GEM_RX_BD_WRAP_BIT);
		bdptr->ctrl = 0x00000000;
		++bdptr;
	}

	uint32_t last_rx_addr = (uint32_t)POINTER_TO_UINT(dev_data->first_rx_buffer) +
				(buf_iter * dev_conf->rx_buffer_size);
	bdptr->addr = (((uint32_t)last_rx_addr) & ~ETH_XLNX_GEM_RX_BD_USED_BIT) |
		      ETH_XLNX_GEM_RX_BD_WRAP_BIT;
	bdptr->ctrl = 0x00000000;

	/*
	 * Set initial TX BD data -> comp. Zynq-7000 TRM, Chapter 16.3.5,
	 * "Transmit Buffer Descriptor List". For TX BDs, the 'used' and
	 * 'wrap' bits are located at [31:30] in the control word. For TX
	 * BDs, a set 'used' is the stop marker to iterate no further for
	 * TX data to transmit. Indicate no data to transmit by setting
	 * 'used' in all TX BDs. In the last BD, the 'wrap' bit must be set.
	 */
	bdptr = dev_data->tx_bd_ring.first_bd;

	for (buf_iter = 0; buf_iter < (dev_conf->tx_bd_count - 1); buf_iter++) {
		bdptr->addr = (uint32_t)POINTER_TO_UINT(dev_data->first_tx_buffer) +
			      (buf_iter * dev_conf->tx_buffer_size);
		bdptr->ctrl = ETH_XLNX_GEM_TX_BD_USED_BIT;
		++bdptr;
	}

	bdptr->addr = (uint32_t)POINTER_TO_UINT(dev_data->first_tx_buffer) +
		      (buf_iter * (uint32_t)dev_conf->tx_buffer_size);
	bdptr->ctrl = (ETH_XLNX_GEM_TX_BD_WRAP_BIT | ETH_XLNX_GEM_TX_BD_USED_BIT);

#ifdef CONFIG_SOC_XILINX_ZYNQMP
	/*
	 * On the UltraScale, configure the tie-off dummy buffer descriptors.
	 * For both of them, set the 'wrap' bit, for the RX tie-off BD indicate
	 * that this BD is not available for data reception, for the TX tie-off
	 * BD indicate that there's no data to be transferred in there.
	 */

	bdptr = dev_data->rx_bd_ring.tie_off_bd;
	bdptr->addr = (uint32_t)POINTER_TO_UINT(dev_data->rx_tie_off_buffer) |
		      ETH_XLNX_GEM_RX_BD_USED_BIT | ETH_XLNX_GEM_RX_BD_WRAP_BIT;
	bdptr->ctrl = 0x00000000;

	bdptr = dev_data->tx_bd_ring.tie_off_bd;
	bdptr->addr = (uint32_t)POINTER_TO_UINT(dev_data->tx_tie_off_buffer);
	bdptr->ctrl = ETH_XLNX_GEM_TX_BD_WRAP_BIT | ETH_XLNX_GEM_TX_BD_USED_BIT;
#endif /* CONFIG_SOC_XILINX_ZYNQMP */

	/* Set free count/current index in the RX/TX BD ring data */
	dev_data->rx_bd_ring.next_to_process = 0;
	dev_data->rx_bd_ring.next_to_use     = 0;
	dev_data->rx_bd_ring.free_bds        = dev_conf->rx_bd_count;
	dev_data->tx_bd_ring.next_to_process = 0;
	dev_data->tx_bd_ring.next_to_use     = 0;
	dev_data->tx_bd_ring.free_bds        = dev_conf->tx_bd_count;

	/*
	 * Write pointers to the first RX/TX BD to the controller.
	 * On both the Zynq-7000 and the UltraScale, the legacy 32-bit
	 * RXQBASE/TXQBASE registers are the effective registers.
	 * On the UltraScale, the retrofitted 64-bit RXQBASE/TXQBASE
	 * registers must point to the single dummy tie-off BD for
	 * both the RX and TX direction.
	 */
	sys_write32((uint32_t)POINTER_TO_UINT(dev_data->rx_bd_ring.first_bd),
		    DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_RXQBASE_OFFSET);
	sys_write32((uint32_t)POINTER_TO_UINT(dev_data->tx_bd_ring.first_bd),
		    DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_TXQBASE_OFFSET);
#ifdef CONFIG_SOC_XILINX_ZYNQMP
	sys_write32(0x00000000, DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_RX1QBASEH_OFFSET);
	sys_write32((uint32_t)POINTER_TO_UINT(dev_data->rx_bd_ring.tie_off_bd),
		    DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_RX1QBASEL_OFFSET);
	sys_write32(0x00000000, DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_TX1QBASEH_OFFSET);
	sys_write32((uint32_t)POINTER_TO_UINT(dev_data->tx_bd_ring.tie_off_bd),
		    DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_TX1QBASEL_OFFSET);
#endif /* CONFIG_SOC_XILINX_ZYNQMP */
}

/**
 * @brief Rebuild a halted RX queue and restart DMA at descriptor zero.
 * @param dev Pointer to the device data
 */
static void eth_xlnx_gem_reset_rx_queue(const struct device *dev)
{
	const struct eth_xlnx_gem_dev_cfg *dev_conf = DEV_CFG(dev);
	struct eth_xlnx_gem_dev_data *dev_data = DEV_DATA(dev);
	k_spinlock_key_t key = k_spin_lock(&dev_data->nwcfg_lock);
	uint32_t ctrl = sys_read32(DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_NWCTRL_OFFSET);

	/* RXQBASE writes are ignored while RX is enabled (UG585, gem.rx_qbar). */
	sys_write32(ctrl & ~ETH_XLNX_GEM_NWCTRL_RXEN_BIT,
		    DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_NWCTRL_OFFSET);
	barrier_dmem_fence_full();

	dev_data->diag.rx_queue_resets++;

	for (uint32_t i = 0U; i < dev_conf->rx_bd_count; i++) {
		uint32_t addr = (uint32_t)dev_data->first_rx_buffer +
				(i * dev_conf->rx_buffer_size);
		struct eth_xlnx_gem_bd *bd = &dev_data->rx_bd_ring.first_bd[i];

		/*
		 * A descriptor the controller has written and the driver has
		 * not delivered is about to be thrown away. Counting the ones
		 * that start a frame counts frames rather than buffers.
		 */
		if ((sys_read32((uintptr_t)&bd->addr) & ETH_XLNX_GEM_RX_BD_USED_BIT) != 0U &&
		    (sys_read32((uintptr_t)&bd->ctrl) &
		     ETH_XLNX_GEM_RX_BD_START_OF_FRAME_BIT) != 0U) {
			dev_data->diag.rx_reset_discards++;
		}

		addr &= ~(ETH_XLNX_GEM_RX_BD_USED_BIT | ETH_XLNX_GEM_RX_BD_WRAP_BIT);
		if (i == (dev_conf->rx_bd_count - 1U)) {
			addr |= ETH_XLNX_GEM_RX_BD_WRAP_BIT;
		}
		sys_write32(0U, (uintptr_t)&bd->ctrl);
		sys_write32(addr, (uintptr_t)&bd->addr);
	}
	dev_data->rx_bd_ring.next_to_process = 0U;
	dev_data->rx_bd_ring.next_to_use = 0U;
	dev_data->rx_bd_ring.free_bds = dev_conf->rx_bd_count;

	/* Publish the rebuilt ring before resetting the hardware cursor. */
	barrier_dmem_fence_full();
	sys_write32((uint32_t)dev_data->rx_bd_ring.first_bd,
		    DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_RXQBASE_OFFSET);
	sys_write32(ctrl, DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_NWCTRL_OFFSET);
	k_spin_unlock(&dev_data->nwcfg_lock, key);
}

/**
 * @brief Queues one of the current GEM instance's deferred work items.
 * Submits to the work queue owned by this driver if one is configured,
 * otherwise to the system work queue, which is the historical behaviour.
 *
 * @param work Pointer to the work item to be submitted
 */
static void eth_xlnx_gem_submit_work(struct k_work *work)
{
#ifdef CONFIG_ETH_XLNX_GEM_RX_THREAD
	k_work_submit_to_queue(&eth_xlnx_gem_workq, work);
#else
	k_work_submit(work);
#endif
}

/**
 * @brief GEM RX data pending handler wrapper for the work queue
 * Wraps the RX data pending handler, eth_xlnx_gem_handle_rx_pending,
 * for the scenario in which the current GEM device is configured
 * to defer RX pending / TX done indication handling to the system
 * work queue. In this case, the work item received by this wrapper
 * function will be enqueued from within the ISR if the corresponding
 * bit is set within the controller's interrupt status register
 * (gem.intr_status).
 *
 * @param item Pointer to the work item enqueued by the ISR which
 *             facilitates access to the current device's data
 */
static void eth_xlnx_gem_rx_pending_work(struct k_work *item)
{
	struct eth_xlnx_gem_dev_data *dev_data = CONTAINER_OF(item,
		struct eth_xlnx_gem_dev_data, rx_pend_work);
	const struct device *dev = net_if_get_device(dev_data->iface);

	DEVICE_DT_INST_ASSUME_ANY(dev);

	eth_xlnx_gem_handle_rx_pending(dev);
}

/**
 * @brief GEM RX data pending handler
 * This handler is called either from within the ISR or from the
 * context of the system work queue whenever the RX data pending bit
 * is set in the controller's interrupt status register (gem.intr_status).
 * No further RX data pending interrupts will be triggered until this
 * handler has been executed, which eventually clears the corresponding
 * interrupt status bit. This function acquires the incoming packet
 * data from the DMA memory area via the RX buffer descriptors and copies
 * the data to a packet which will then be handed over to the network
 * stack.
 *
 * @param dev Pointer to the device data
 */
static void eth_xlnx_gem_handle_rx_pending(const struct device *dev)
{
	const struct eth_xlnx_gem_dev_cfg *dev_conf = DEV_CFG(dev);
	struct eth_xlnx_gem_dev_data *dev_data = DEV_DATA(dev);
	mem_addr_t reg_addr;
	mem_addr_t reg_ctrl;
	uint32_t reg_val;
	uint8_t first_bd_idx;
	uint8_t last_bd_idx;
	uint8_t	curr_bd_idx;
	uint32_t rx_data_length;
	uint32_t rx_data_remaining;
	struct net_pkt *pkt;
	uint32_t skipped_bds = 0U;

	uint32_t rx_status = sys_read32(DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_RXSR_OFFSET);
	bool reset_rx = false;

	/* A halted queue can contain an incomplete frame with no EOF. */
	if ((rx_status & (ETH_XLNX_GEM_RXSR_BNA_BIT | ETH_XLNX_GEM_RXSR_OVERRUN_BIT)) != 0U) {
		goto rx_done;
	}

	while (1) {
		curr_bd_idx = dev_data->rx_bd_ring.next_to_process;
		first_bd_idx = last_bd_idx = curr_bd_idx;
		reg_addr = POINTER_TO_UINT(&dev_data->rx_bd_ring.first_bd[first_bd_idx].addr);
		reg_ctrl = POINTER_TO_UINT(&dev_data->rx_bd_ring.first_bd[first_bd_idx].ctrl);

		/*
		 * Basic precondition checks for the current BD's
		 * address and control words
		 */
		reg_val = sys_read32(reg_addr);
		if ((reg_val & ETH_XLNX_GEM_RX_BD_USED_BIT) == 0) {
			/*
			 * No new data contained in the current BD
			 * -> break out of the RX loop
			 */
			break;
		}
		reg_val = sys_read32(reg_ctrl);
		if ((reg_val & ETH_XLNX_GEM_RX_BD_START_OF_FRAME_BIT) == 0) {
			/*
			 * Although the current BD is marked as 'used', it
			 * doesn't contain the SOF bit.
			 */
			/* Resync to the next SOF, using the normal BD release path. */
			reg_val = sys_read32(reg_addr) & ~ETH_XLNX_GEM_RX_BD_USED_BIT;
			sys_write32(reg_val, reg_addr);
			dev_data->rx_bd_ring.next_to_process =
				(first_bd_idx + 1U) % dev_conf->rx_bd_count;
			skipped_bds++;
			continue;
		}

		/*
		 * As long as the current BD doesn't have the EOF bit set,
		 * iterate forwards until the EOF bit is encountered. Only
		 * the BD containing the EOF bit also contains the length
		 * of the received packet which spans multiple buffers.
		 */
		do {
			reg_ctrl = POINTER_TO_UINT(
				&dev_data->rx_bd_ring.first_bd[last_bd_idx].ctrl);
			reg_val  = sys_read32(reg_ctrl);
			rx_data_length = rx_data_remaining =
					 (reg_val & ETH_XLNX_GEM_RX_BD_FRAME_LENGTH_MASK);
			if ((reg_val & ETH_XLNX_GEM_RX_BD_END_OF_FRAME_BIT) == 0) {
				last_bd_idx = (last_bd_idx + 1) % dev_conf->rx_bd_count;
				if (last_bd_idx == first_bd_idx) {
					reset_rx = true;
					goto rx_done;
				}
			}
		} while ((reg_val & ETH_XLNX_GEM_RX_BD_END_OF_FRAME_BIT) == 0);

		/*
		 * Store the position of the first BD behind the end of the
		 * frame currently being processed as 'next to process'
		 */
		dev_data->rx_bd_ring.next_to_process = (last_bd_idx + 1) %
						      dev_conf->rx_bd_count;

		/*
		 * Allocate a destination packet from the network stack
		 * now that the total frame length is known.
		 */
		pkt = net_pkt_rx_alloc_with_buffer(dev_data->iface, rx_data_length,
						   NET_AF_UNSPEC, 0, K_NO_WAIT);
		if (pkt == NULL) {
			LOG_ERR_RATELIMIT_RATE(1000, "RX packet buffer alloc failed: %u bytes",
				rx_data_length);
#ifdef CONFIG_NET_STATISTICS_ETHERNET
			dev_data->stats.errors.rx++;
			dev_data->stats.error_details.rx_no_buffer_count++;
#endif
		}

		/*
		 * Copy data from all involved RX buffers into the allocated
		 * packet's data buffer. If we don't have a packet buffer be-
		 * cause none are available, we still have to iterate over all
		 * involved BDs in order to properly release them for re-use
		 * by the controller.
		 */
		do {
			uint32_t bd_data_length =
				(rx_data_remaining < dev_conf->rx_buffer_size) ?
				rx_data_remaining : dev_conf->rx_buffer_size;

			if (pkt != NULL) {
				eth_xlnx_gem_rx_invd_buffer(dev, curr_bd_idx, bd_data_length);
				net_pkt_write(pkt, UINT_TO_POINTER(
					      dev_data->rx_bd_ring.first_bd[curr_bd_idx].addr &
					      ETH_XLNX_GEM_RX_BD_BUFFER_ADDR_MASK),
					      bd_data_length);
			}
			rx_data_remaining -= bd_data_length;

			/*
			 * The entire packet data of the current BD has been
			 * processed, on to the next BD -> preserve the RX BD's
			 * 'wrap' bit & address, but clear the 'used' bit.
			 */
			reg_addr = POINTER_TO_UINT(
				&dev_data->rx_bd_ring.first_bd[curr_bd_idx].addr);
			reg_val	 = sys_read32(reg_addr);
			reg_val &= ~ETH_XLNX_GEM_RX_BD_USED_BIT;
			sys_write32(reg_val, reg_addr);

			curr_bd_idx = (curr_bd_idx + 1) % dev_conf->rx_bd_count;
		} while (curr_bd_idx != ((last_bd_idx + 1) % dev_conf->rx_bd_count));

		/* Propagate the received packet to the network stack */
		if (pkt != NULL) {
			if (net_recv_data(dev_data->iface, pkt) < 0) {
				LOG_ERR_RATELIMIT_RATE(
					1000, "%s RX packet hand-over to IP stack failed",
					dev->name);
				net_pkt_unref(pkt);
			}
		}
	}

rx_done:
	if (skipped_bds != 0U) {
		LOG_ERR_RATELIMIT_RATE(1000, "%s RX resync skipped %u BDs", dev->name, skipped_bds);
	}

	/* Read and clear RX status, including buffer-not-available and overrun. */
	rx_status |= sys_read32(DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_RXSR_OFFSET);
	if (reset_rx || skipped_bds != 0U ||
	    (rx_status & (ETH_XLNX_GEM_RXSR_BNA_BIT | ETH_XLNX_GEM_RXSR_OVERRUN_BIT)) != 0U) {
		LOG_ERR_RATELIMIT_RATE(1000, "%s RX queue reset, status 0x%08X",
				       dev->name, rx_status);
		eth_xlnx_gem_reset_rx_queue(dev);
	}
	sys_write32(rx_status & ETH_XLNX_GEM_RXSRCLR_MASK,
		    DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_RXSR_OFFSET);
	/* Re-enable the frame received interrupt source */
	sys_write32(ETH_XLNX_GEM_IXR_FRAME_RX_BIT,
		    DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_IER_OFFSET);
}

/**
 * @brief GEM TX done handler wrapper for the work queue
 * Wraps the TX done handler, eth_xlnx_gem_handle_tx_done,
 * for the scenario in which the current GEM device is configured
 * to defer RX pending / TX done indication handling to the system
 * work queue. In this case, the work item received by this wrapper
 * function will be enqueued from within the ISR if the corresponding
 * bit is set within the controller's interrupt status register
 * (gem.intr_status).
 *
 * @param item Pointer to the work item enqueued by the ISR which
 *             facilitates access to the current device's data
 */
static void eth_xlnx_gem_tx_done_work(struct k_work *item)
{
	struct eth_xlnx_gem_dev_data *dev_data = CONTAINER_OF(item,
		struct eth_xlnx_gem_dev_data, tx_done_work);
	const struct device *dev = net_if_get_device(dev_data->iface);

	DEVICE_DT_INST_ASSUME_ANY(dev);

	eth_xlnx_gem_handle_tx_done(dev);
}

/**
 * @brief GEM TX done handler
 * This handler is called either from within the ISR or from the
 * context of the system work queue whenever the TX done bit is set
 * in the controller's interrupt status register (gem.intr_status).
 * No further TX done interrupts will be triggered until this handler
 * has been executed, which eventually clears the corresponding
 * interrupt status bit. Once this handler reaches the end of its
 * execution, the eth_xlnx_gem_send call which effectively triggered
 * it is unblocked by posting to the current GEM's TX done semaphore
 * on which the send function is blocking.
 *
 * @param dev Pointer to the device data
 */
static void eth_xlnx_gem_handle_tx_done(const struct device *dev)
{
	const struct eth_xlnx_gem_dev_cfg *dev_conf = DEV_CFG(dev);
	struct eth_xlnx_gem_dev_data *dev_data = DEV_DATA(dev);
	mem_addr_t reg_ctrl;
	uint32_t reg_val;
	uint8_t curr_bd_idx;
	uint8_t first_bd_idx;
	uint8_t bds_processed = 0;
	uint8_t bd_is_last;

	/*
	 * TODO Evaluate error flags from TX status register word
	 * here for proper error handling
	 */

	if (dev_conf->defer_txd_to_queue) {
		k_sem_take(&(dev_data->tx_bd_ring.ring_sem), K_FOREVER);
	}

#ifdef CONFIG_ETH_XLNX_GEM_TX_ASYNC
	{
		uint8_t frames = 0;

		/*
		 * Several transmissions can be in flight, and one completion
		 * interrupt can cover more than one of them, so reclaim every
		 * transmission the controller has marked as transmitted.
		 */
		while (eth_xlnx_gem_tx_reclaim_frame(dev, true) != 0) {
			frames++;
		}

		if (dev_conf->defer_txd_to_queue) {
			k_sem_give(&(dev_data->tx_bd_ring.ring_sem));
		}

		sys_write32(0xFFFFFFFFU,
			    DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_TXSR_OFFSET);
		sys_write32(ETH_XLNX_GEM_IXR_TX_COMPLETE_BIT,
			    DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_IER_OFFSET);

		if (frames != 0) {
			/* Release a sender waiting for room in the ring */
			k_sem_give(&dev_data->tx_space_sem);
		}
		return;
	}
#endif

#if defined(CONFIG_ETH_XLNX_GEM_TX_RECLAIM) && !defined(CONFIG_ETH_XLNX_GEM_TX_ASYNC)
	if (dev_data->tx_bd_ring.free_bds == dev_conf->tx_bd_count) {
		/*
		 * No transmission is outstanding, so this confirmation belongs
		 * to a frame whose descriptors eth_xlnx_gem_send() has already
		 * returned to the ring after waiting for it timed out. Walking
		 * the ring from here would reclaim descriptors that a later
		 * transmission is using.
		 */
		if (dev_conf->defer_txd_to_queue) {
			k_sem_give(&(dev_data->tx_bd_ring.ring_sem));
		}

		sys_write32(0xFFFFFFFFU,
			    DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_TXSR_OFFSET);
		sys_write32(ETH_XLNX_GEM_IXR_TX_COMPLETE_BIT,
			    DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_IER_OFFSET);
		return;
	}
#endif

	curr_bd_idx = first_bd_idx = dev_data->tx_bd_ring.next_to_process;
	reg_ctrl = POINTER_TO_UINT(&dev_data->tx_bd_ring.first_bd[curr_bd_idx].ctrl);
	reg_val  = sys_read32(reg_ctrl);

	do {
		++bds_processed;

		/*
		 * TODO Evaluate error flags from current BD control word
		 * here for proper error handling
		 */

		/*
		 * Check if the BD we're currently looking at is the last BD
		 * of the current transmission
		 */
		bd_is_last = ((reg_val & ETH_XLNX_GEM_TX_BD_LAST_BIT) != 0) ? 1 : 0;

		/*
		 * Reset control word of the current BD, clear everything but
		 * the 'wrap' bit, then set the 'used' bit
		 */
		reg_val &= ETH_XLNX_GEM_TX_BD_WRAP_BIT;
		reg_val |= ETH_XLNX_GEM_TX_BD_USED_BIT;
		sys_write32(reg_val, reg_ctrl);

		/* Move on to the next BD or break out of the loop */
		if (bd_is_last == 1) {
			break;
		}
		curr_bd_idx = (curr_bd_idx + 1) % dev_conf->tx_bd_count;
		reg_ctrl = POINTER_TO_UINT(&dev_data->tx_bd_ring.first_bd[curr_bd_idx].ctrl);
		reg_val  = sys_read32(reg_ctrl);
	} while (bd_is_last == 0 && curr_bd_idx != first_bd_idx);

	if (curr_bd_idx == first_bd_idx && bd_is_last == 0) {
		LOG_WRN_RATELIMIT_RATE(1000, "%s TX done handling wrapped around", dev->name);
	}

	dev_data->tx_bd_ring.next_to_process =
		(dev_data->tx_bd_ring.next_to_process + bds_processed) %
		dev_conf->tx_bd_count;
	dev_data->tx_bd_ring.free_bds += bds_processed;

	if (dev_conf->defer_txd_to_queue) {
		k_sem_give(&(dev_data->tx_bd_ring.ring_sem));
	}

	/* Clear the TX status register */
	sys_write32(0xFFFFFFFFU, DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_TXSR_OFFSET);

	/* Re-enable the TX complete interrupt source */
	sys_write32(ETH_XLNX_GEM_IXR_TX_COMPLETE_BIT,
		    DEVICE_MMIO_NAMED_GET(dev, mac) + ETH_XLNX_GEM_IER_OFFSET);

	/* Indicate completion to a blocking eth_xlnx_gem_send() call */
	k_sem_give(&dev_data->tx_done_sem);
}

/**
 * @brief PHY event callback function
 * This handler function is called whenever a link state change or a
 * link speed change is indicated by the associated PHY.
 *
 * @param dev Pointer to the device data
 * @param state Updated PHY link/speed state
 * @param eth_dev Pointer to the GEM instance's device struct
 */
static void eth_xlnx_gem_phy_cb(const struct device *phy,
				struct phy_link_state *state,
				void *eth_dev)
{
	const struct device *dev = (const struct device *)eth_dev;
	struct eth_xlnx_gem_dev_data *dev_data = DEV_DATA(dev);

	if (state->is_up) {
		eth_xlnx_gem_configure_clocks(dev, state);
		eth_xlnx_gem_set_nwcfg_link_speed(dev, state);
	}

	net_eth_carrier_set(dev_data->iface, state->is_up);
}

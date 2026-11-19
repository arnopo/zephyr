/*
 * Copyright (c) 2026 STMicroelectronics
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT st_mbox_stm32_ipcc

#include <errno.h>

#include <zephyr/device.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/clock_control/stm32_clock_control.h>
#include <zephyr/drivers/mbox.h>
#include <zephyr/irq.h>
#include <zephyr/logging/log.h>
#include <zephyr/spinlock.h>
#include <zephyr/sys/util.h>

#include <soc.h>
#include <stm32_ll_ipcc.h>

LOG_MODULE_REGISTER(mbox_stm32_ipcc, CONFIG_MBOX_LOG_LEVEL);

/* Access the LL API for the local (OWN) or remote (OTHER) processor side of an instance */
#define IPCC_OWN(cfg, fn, ...)                                                                     \
	(((cfg)->proc_id == 1U) ? LL_C1_IPCC_##fn((cfg)->ipcc, ##__VA_ARGS__)                      \
				: LL_C2_IPCC_##fn((cfg)->ipcc, ##__VA_ARGS__))
#define IPCC_OTHER(cfg, fn, ...)                                                                   \
	(((cfg)->proc_id == 1U) ? LL_C2_IPCC_##fn((cfg)->ipcc, ##__VA_ARGS__)                      \
				: LL_C1_IPCC_##fn((cfg)->ipcc, ##__VA_ARGS__))

struct mbox_stm32_ipcc_chan {
	mbox_callback_t cb;
	void *user_data;
};

struct mbox_stm32_ipcc_config {
	IPCC_TypeDef *ipcc;
	const struct stm32_pclken *pclken;
	void (*irq_config_func)(void);
	struct mbox_stm32_ipcc_chan *chans;
	uint32_t num_ch;
	uint8_t proc_id;
};

struct mbox_stm32_ipcc_data {
	struct k_spinlock lock;
};

static void mbox_stm32_ipcc_rx_isr(const struct device *dev)
{
	const struct mbox_stm32_ipcc_config *cfg = dev->config;

	for (uint32_t ch = 0U; ch < cfg->num_ch; ch++) {
		uint32_t mask = BIT(ch);

		if ((IPCC_OTHER(cfg, IsActiveFlag_CHx, mask) == 0U) ||
		    (IPCC_OWN(cfg, IsEnabledReceiveChannel, mask) == 0U)) {
			continue;
		}

		if (cfg->chans[ch].cb != NULL) {
			cfg->chans[ch].cb(dev, ch, cfg->chans[ch].user_data, NULL);
		}

		/* Acknowledge so the remote can signal this channel again */
		IPCC_OWN(cfg, ClearFlag_CHx, mask);
	}
}

static int mbox_stm32_ipcc_send(const struct device *dev, mbox_channel_id_t channel,
				const struct mbox_msg *msg)
{
	const struct mbox_stm32_ipcc_config *cfg = dev->config;

	if (msg != NULL) {
		return -EMSGSIZE;
	}

	if (channel >= cfg->num_ch) {
		return -EINVAL;
	}

	if (IPCC_OWN(cfg, IsActiveFlag_CHx, BIT(channel)) != 0U) {
		return -EBUSY;
	}

	IPCC_OWN(cfg, SetFlag_CHx, BIT(channel));

	return 0;
}

static int mbox_stm32_ipcc_register_callback(const struct device *dev, mbox_channel_id_t channel,
					     mbox_callback_t cb, void *user_data)
{
	const struct mbox_stm32_ipcc_config *cfg = dev->config;
	struct mbox_stm32_ipcc_data *data = dev->data;
	k_spinlock_key_t key;

	if (channel >= cfg->num_ch) {
		return -EINVAL;
	}

	key = k_spin_lock(&data->lock);
	cfg->chans[channel].cb = cb;
	cfg->chans[channel].user_data = user_data;
	k_spin_unlock(&data->lock, key);

	return 0;
}

static int mbox_stm32_ipcc_mtu_get(const struct device *dev)
{
	ARG_UNUSED(dev);

	/* Signalling only */
	return 0;
}

static uint32_t mbox_stm32_ipcc_max_channels_get(const struct device *dev)
{
	const struct mbox_stm32_ipcc_config *cfg = dev->config;

	return cfg->num_ch;
}

static int mbox_stm32_ipcc_set_enabled(const struct device *dev, mbox_channel_id_t channel,
				       bool enabled)
{
	const struct mbox_stm32_ipcc_config *cfg = dev->config;
	struct mbox_stm32_ipcc_data *data = dev->data;
	k_spinlock_key_t key;
	int ret = 0;

	if (channel >= cfg->num_ch) {
		return -EINVAL;
	}

	key = k_spin_lock(&data->lock);

	if ((IPCC_OWN(cfg, IsEnabledReceiveChannel, BIT(channel)) != 0U) == enabled) {
		ret = -EALREADY;
	} else if (enabled) {
		IPCC_OWN(cfg, EnableReceiveChannel, BIT(channel));
	} else {
		IPCC_OWN(cfg, DisableReceiveChannel, BIT(channel));
	}

	k_spin_unlock(&data->lock, key);

	return ret;
}

static int mbox_stm32_ipcc_init(const struct device *dev)
{
	const struct mbox_stm32_ipcc_config *cfg = dev->config;
	uint32_t hw_num_ch;

	if (cfg->pclken != NULL) {
		const struct device *clk = DEVICE_DT_GET(STM32_CLOCK_CONTROL_NODE);

		if (!device_is_ready(clk)) {
			return -ENODEV;
		}

		if (clock_control_on(clk, (clock_control_subsys_t)cfg->pclken) != 0) {
			return -EIO;
		}
	}

	hw_num_ch = LL_IPCC_GetChannelNumber(cfg->ipcc);
	if (cfg->num_ch > hw_num_ch) {
		LOG_ERR("%u channels configured, hardware has %u", cfg->num_ch, hw_num_ch);
		return -EINVAL;
	}

	IPCC_OWN(cfg, DisableIT_TXF);
	IPCC_OWN(cfg, DisableIT_RXO);

	/* Receive channels stay masked until enabled through mbox_set_enabled() */
	for (uint32_t ch = 0U; ch < cfg->num_ch; ch++) {
		IPCC_OWN(cfg, DisableReceiveChannel, BIT(ch));
		IPCC_OWN(cfg, DisableTransmitChannel, BIT(ch));
	}

	IPCC_OWN(cfg, EnableIT_RXO);

	cfg->irq_config_func();

	return 0;
}

static DEVICE_API(mbox, mbox_stm32_ipcc_driver_api) = {
	.send = mbox_stm32_ipcc_send,
	.register_callback = mbox_stm32_ipcc_register_callback,
	.mtu_get = mbox_stm32_ipcc_mtu_get,
	.max_channels_get = mbox_stm32_ipcc_max_channels_get,
	.set_enabled = mbox_stm32_ipcc_set_enabled,
};

#define MBOX_STM32_IPCC_INIT(n)                                                                    \
	COND_CODE_1(DT_INST_NODE_HAS_PROP(n, clocks),                                              \
		    (static const struct stm32_pclken mbox_stm32_ipcc_pclken_##n =                 \
			     STM32_DT_INST_CLOCK_INFO(n);),                                        \
		    ())                                                                            \
                                                                                                   \
	static struct mbox_stm32_ipcc_chan                                                         \
		mbox_stm32_ipcc_chans_##n[DT_INST_PROP(n, st_channels_count)];                     \
                                                                                                   \
	static void mbox_stm32_ipcc_irq_config_##n(void)                                           \
	{                                                                                          \
		IRQ_CONNECT(DT_INST_IRQ_BY_NAME(n, rxo, irq),                                      \
			    DT_INST_IRQ_BY_NAME(n, rxo, priority), mbox_stm32_ipcc_rx_isr,         \
			    DEVICE_DT_INST_GET(n), 0);                                             \
		irq_enable(DT_INST_IRQ_BY_NAME(n, rxo, irq));                                      \
	}                                                                                          \
                                                                                                   \
	static const struct mbox_stm32_ipcc_config mbox_stm32_ipcc_config_##n = {                  \
		.ipcc = (IPCC_TypeDef *)DT_INST_REG_ADDR(n),                                       \
		.pclken = COND_CODE_1(DT_INST_NODE_HAS_PROP(n, clocks),                            \
				      (&mbox_stm32_ipcc_pclken_##n), (NULL)),                      \
		.irq_config_func = mbox_stm32_ipcc_irq_config_##n,                                 \
		.chans = mbox_stm32_ipcc_chans_##n,                                                \
		.num_ch = DT_INST_PROP(n, st_channels_count),                                      \
		.proc_id = DT_INST_PROP(n, st_proc_id),                                            \
	};                                                                                         \
                                                                                                   \
	static struct mbox_stm32_ipcc_data mbox_stm32_ipcc_data_##n;                               \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(n, mbox_stm32_ipcc_init, NULL, &mbox_stm32_ipcc_data_##n,            \
			      &mbox_stm32_ipcc_config_##n, POST_KERNEL, CONFIG_MBOX_INIT_PRIORITY, \
			      &mbox_stm32_ipcc_driver_api);

DT_INST_FOREACH_STATUS_OKAY(MBOX_STM32_IPCC_INIT)

/*
 * Copyright (c) 2026 The ZMK Contributors
 *
 * SPDX-License-Identifier: MIT
 */

#define DT_DRV_COMPAT zephyr_adc_filter

#include <errno.h>
#include <limits.h>
#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(zephyr_adc_filter, CONFIG_ZEPHYR_ADC_FILTER_LOG_LEVEL);

struct adc_filter_config {
	const struct adc_dt_spec *source_specs;
	size_t channel_count;
	size_t sample_count;
	uint16_t moving_average_window;
	uint16_t median_window;
	uint16_t iir_alpha_num;
	uint16_t iir_alpha_den;
	uint32_t debug_channel_mask;
};

struct adc_filter_data {
	struct k_mutex lock;
	bool *channel_configured;
	int16_t *samples;
	int16_t *scratch;
	int32_t *iir_state;
	bool *iir_state_valid;
};

static int adc_filter_selected_channel(const struct adc_sequence *sequence)
{
	if (sequence->channels == 0U) {
		return -EINVAL;
	}

	if ((sequence->channels & (sequence->channels - 1U)) != 0U) {
		return -ENOTSUP;
	}

	return (int)__builtin_ctz(sequence->channels);
}

static int32_t adc_filter_moving_average(const int16_t *samples, size_t count)
{
	int64_t sum = 0;

	for (size_t i = 0; i < count; i++) {
		sum += samples[i];
	}

	/* Round toward nearest integer while preserving sign. */
	if (sum >= 0) {
		return (int32_t)((sum + (int64_t)(count / 2U)) / (int64_t)count);
	}

	return (int32_t)((sum - (int64_t)(count / 2U)) / (int64_t)count);
}

static int32_t adc_filter_median(int16_t *scratch, const int16_t *samples, size_t count)
{
	for (size_t i = 0; i < count; i++) {
		scratch[i] = samples[i];
	}

	for (size_t i = 1; i < count; i++) {
		int16_t key = scratch[i];
		size_t j = i;

		while (j > 0U && scratch[j - 1U] > key) {
			scratch[j] = scratch[j - 1U];
			j--;
		}

		scratch[j] = key;
	}

	return scratch[count / 2U];
}

static int adc_filter_channel_setup(const struct device *dev,
				    const struct adc_channel_cfg *channel_cfg)
{
	const struct adc_filter_config *cfg = dev->config;
	struct adc_filter_data *data = dev->data;
	struct adc_channel_cfg source_cfg = *channel_cfg;
	int ret;

	if (channel_cfg->channel_id >= cfg->channel_count) {
		LOG_ERR("Invalid filtered channel %u", channel_cfg->channel_id);
		return -EINVAL;
	}

	source_cfg.channel_id = cfg->source_specs[channel_cfg->channel_id].channel_id;

	ret = adc_channel_setup(cfg->source_specs[channel_cfg->channel_id].dev, &source_cfg);
	if (ret < 0) {
		LOG_ERR("Failed to setup source channel %u: %d", source_cfg.channel_id, ret);
		return ret;
	}

	k_mutex_lock(&data->lock, K_FOREVER);
	data->channel_configured[channel_cfg->channel_id] = true;
	k_mutex_unlock(&data->lock);

	return 0;
}

static int adc_filter_read(const struct device *dev, const struct adc_sequence *sequence)
{
	const struct adc_filter_config *cfg = dev->config;
	struct adc_filter_data *data = dev->data;
	int selected_channel;
	const struct adc_dt_spec *source;
	int ret;
	int32_t filtered;
	int16_t raw_input = 0;

	if (sequence->buffer == NULL || sequence->buffer_size < sizeof(int16_t)) {
		return -EINVAL;
	}

	if (sequence->options != NULL) {
		return -ENOTSUP;
	}

	selected_channel = adc_filter_selected_channel(sequence);
	if (selected_channel < 0) {
		return selected_channel;
	}

	if ((size_t)selected_channel >= cfg->channel_count) {
		return -EINVAL;
	}

	source = &cfg->source_specs[selected_channel];

	k_mutex_lock(&data->lock, K_FOREVER);

	if (!data->channel_configured[selected_channel]) {
		k_mutex_unlock(&data->lock);
		return -EINVAL;
	}

	for (size_t i = 0; i < cfg->sample_count; i++) {
		int16_t raw_sample = 0;
		struct adc_sequence source_sequence = *sequence;

		source_sequence.channels = BIT(source->channel_id);
		source_sequence.buffer = &raw_sample;
		source_sequence.buffer_size = sizeof(raw_sample);
		source_sequence.options = NULL;

		ret = adc_read(source->dev, &source_sequence);
		if (ret < 0) {
			k_mutex_unlock(&data->lock);
			return ret;
		}

		data->samples[i] = raw_sample;
		if (i == 0U) {
			raw_input = raw_sample;
		}
	}

	if (cfg->median_window > 0U) {
		filtered = adc_filter_median(data->scratch, data->samples, cfg->median_window);
	} else if (cfg->moving_average_window > 0U) {
		filtered = adc_filter_moving_average(data->samples, cfg->moving_average_window);
	} else {
		filtered = data->samples[0];
	}

	if (cfg->iir_alpha_num > 0U && cfg->iir_alpha_den > 0U) {
		if (!data->iir_state_valid[selected_channel]) {
			data->iir_state[selected_channel] = filtered;
			data->iir_state_valid[selected_channel] = true;
		} else {
			int64_t num = cfg->iir_alpha_num;
			int64_t den = cfg->iir_alpha_den;
			int64_t prev = data->iir_state[selected_channel];
			int64_t next = (num * filtered) + ((den - num) * prev);

			next = (next >= 0) ? (next + (den / 2)) / den : (next - (den / 2)) / den;
			data->iir_state[selected_channel] = (int32_t)next;
		}

		filtered = data->iir_state[selected_channel];
	}

	*(int16_t *)sequence->buffer = (int16_t)CLAMP(filtered, INT16_MIN, INT16_MAX);

	if (IS_ENABLED(CONFIG_ZEPHYR_ADC_FILTER_DEBUG_VALUES) &&
	    (cfg->debug_channel_mask & BIT(selected_channel)) != 0U) {
		LOG_INF("%s ch%u raw=%d filtered=%d", dev->name, selected_channel, raw_input,
			(int16_t)CLAMP(filtered, INT16_MIN, INT16_MAX));
	}

	k_mutex_unlock(&data->lock);
	return 0;
}

#ifdef CONFIG_ADC_ASYNC
static int adc_filter_read_async(const struct device *dev,
				 const struct adc_sequence *sequence,
				 struct k_poll_signal *async)
{
	int ret = adc_filter_read(dev, sequence);

	if (async != NULL) {
		k_poll_signal_raise(async, ret);
	}

	return ret;
}
#endif

static int adc_filter_init(const struct device *dev)
{
	const struct adc_filter_config *cfg = dev->config;
	struct adc_filter_data *data = dev->data;

	if (cfg->channel_count == 0U) {
		LOG_ERR("At least one source channel is required");
		return -EINVAL;
	}

	if (cfg->median_window > 0U) {
		if (cfg->median_window < 3U || (cfg->median_window % 2U) == 0U) {
			LOG_ERR("median-window must be odd and >= 3");
			return -EINVAL;
		}
	}

	if ((cfg->iir_alpha_num == 0U) != (cfg->iir_alpha_den == 0U)) {
		LOG_ERR("iir-alpha-num and iir-alpha-den must be set together");
		return -EINVAL;
	}

	if (cfg->iir_alpha_den > 0U && cfg->iir_alpha_num >= cfg->iir_alpha_den) {
		LOG_ERR("iir-alpha-num must be smaller than iir-alpha-den");
		return -EINVAL;
	}

	if (cfg->median_window > 0U && cfg->moving_average_window > 0U) {
		LOG_WRN("Both median-window and moving-average-window enabled; median takes precedence");
	}

	if ((cfg->debug_channel_mask >> cfg->channel_count) != 0U) {
		LOG_WRN("debug-channel-mask has bits outside available channels; extra bits ignored");
	}

	for (size_t i = 0; i < cfg->channel_count; i++) {
		if (!adc_is_ready_dt(&cfg->source_specs[i])) {
			LOG_ERR("Source ADC for channel %u not ready", (unsigned int)i);
			return -ENODEV;
		}
	}

	k_mutex_init(&data->lock);
	return 0;
}

#define ADC_FILTER_CHANNEL_COUNT(inst) DT_INST_PROP_LEN(inst, io_channels)
#define ADC_FILTER_SAMPLE_COUNT(inst)                                                        \
	MAX(1, MAX(DT_INST_PROP(inst, moving_average_window), DT_INST_PROP(inst, median_window)))

#define ADC_FILTER_SOURCE_SPEC(idx, inst) ADC_DT_SPEC_GET_BY_IDX(DT_DRV_INST(inst), idx)

#define ADC_FILTER_INIT(inst)                                                                   \
	BUILD_ASSERT(ADC_FILTER_CHANNEL_COUNT(inst) <= CONFIG_ZEPHYR_ADC_FILTER_MAX_CHANNELS,    \
		     "io-channels count exceeds CONFIG_ZEPHYR_ADC_FILTER_MAX_CHANNELS");           \
	BUILD_ASSERT(DT_INST_PROP(inst, moving_average_window) <= CONFIG_ZEPHYR_ADC_FILTER_MAX_WINDOW, \
		     "moving-average-window exceeds CONFIG_ZEPHYR_ADC_FILTER_MAX_WINDOW");        \
	BUILD_ASSERT(DT_INST_PROP(inst, median_window) <= CONFIG_ZEPHYR_ADC_FILTER_MAX_WINDOW,   \
		     "median-window exceeds CONFIG_ZEPHYR_ADC_FILTER_MAX_WINDOW");                \
	BUILD_ASSERT((DT_INST_PROP(inst, median_window) == 0) ||                                   \
		     ((DT_INST_PROP(inst, median_window) >= 3) &&                                 \
		      ((DT_INST_PROP(inst, median_window) % 2) == 1)),                           \
		     "median-window must be odd and >= 3 when enabled");                        \
	BUILD_ASSERT((DT_INST_PROP(inst, iir_alpha_num) == 0) ==                                   \
		     (DT_INST_PROP(inst, iir_alpha_den) == 0),                                  \
		     "iir-alpha-num and iir-alpha-den must both be zero or both be non-zero"); \
	BUILD_ASSERT((DT_INST_PROP(inst, iir_alpha_den) == 0) ||                                   \
		     (DT_INST_PROP(inst, iir_alpha_num) < DT_INST_PROP(inst, iir_alpha_den)),   \
		     "iir-alpha-num must be smaller than iir-alpha-den");                      \
	static const struct adc_dt_spec adc_filter_sources_##inst[] = {                            \
		LISTIFY(ADC_FILTER_CHANNEL_COUNT(inst), ADC_FILTER_SOURCE_SPEC, (,), inst)}; \
	static bool adc_filter_channel_configured_##inst[ADC_FILTER_CHANNEL_COUNT(inst)];          \
	static int16_t adc_filter_samples_##inst[ADC_FILTER_SAMPLE_COUNT(inst)];                   \
	static int16_t adc_filter_scratch_##inst[ADC_FILTER_SAMPLE_COUNT(inst)];                   \
	static int32_t adc_filter_iir_state_##inst[ADC_FILTER_CHANNEL_COUNT(inst)];                \
	static bool adc_filter_iir_state_valid_##inst[ADC_FILTER_CHANNEL_COUNT(inst)];             \
	static const struct adc_filter_config adc_filter_config_##inst = {                          \
		.source_specs = adc_filter_sources_##inst,                                            \
		.channel_count = ADC_FILTER_CHANNEL_COUNT(inst),                                       \
		.sample_count = ADC_FILTER_SAMPLE_COUNT(inst),                                         \
		.moving_average_window = DT_INST_PROP(inst, moving_average_window),                    \
		.median_window = DT_INST_PROP(inst, median_window),                                    \
		.iir_alpha_num = DT_INST_PROP(inst, iir_alpha_num),                                    \
		.iir_alpha_den = DT_INST_PROP(inst, iir_alpha_den),                                    \
		.debug_channel_mask = DT_INST_PROP(inst, debug_channel_mask),                          \
	};                                                                                          \
	static struct adc_filter_data adc_filter_data_##inst = {                                   \
		.channel_configured = adc_filter_channel_configured_##inst,                          \
		.samples = adc_filter_samples_##inst,                                                 \
		.scratch = adc_filter_scratch_##inst,                                                 \
		.iir_state = adc_filter_iir_state_##inst,                                             \
		.iir_state_valid = adc_filter_iir_state_valid_##inst,                                 \
	};                                                                                          \
	static const struct adc_driver_api adc_filter_api_##inst = {                               \
		.channel_setup = adc_filter_channel_setup,                                            \
		.read = adc_filter_read,                                                              \
		IF_ENABLED(CONFIG_ADC_ASYNC, (.read_async = adc_filter_read_async,))                 \
		.ref_internal = DT_INST_PROP(inst, ref_internal_mv),                                  \
	};                                                                                          \
	DEVICE_DT_INST_DEFINE(inst, adc_filter_init, NULL, &adc_filter_data_##inst,               \
		      &adc_filter_config_##inst, POST_KERNEL, CONFIG_ZEPHYR_ADC_FILTER_INIT_PRIORITY, \
		      &adc_filter_api_##inst);

DT_INST_FOREACH_STATUS_OKAY(ADC_FILTER_INIT)

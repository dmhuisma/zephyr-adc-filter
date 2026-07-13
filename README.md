# zephyr-adc-filter

Virtual ADC controller that lets you place filtering between a hardware ADC and
consumers like `adc-keys`.

## What It Does

- Accepts one or more source ADC channels through `io-channels`.
- Exposes filtered channels as a regular ADC controller (`#io-channel-cells = <1>`).
- Can be used by any client that reads Zephyr ADC devices, including `adc-keys`.

## Filters

All filters are disabled by default unless configured in devicetree.

- `moving-average-window`: Burst moving average over N back-to-back reads.
- `median-window`: Burst median over N back-to-back reads (odd, >= 3).
- `iir-alpha-num` + `iir-alpha-den`: Optional first-order IIR low-pass stage.

If both `median-window` and `moving-average-window` are set, median takes
precedence for the burst stage.

## Debug Logging

Configuration for debug output:

- Kconfig gate: `CONFIG_ZEPHYR_ADC_FILTER_DEBUG_VALUES=y`
- Per-instance/per-channel selection: `debug-channel-mask` in devicetree

`debug-channel-mask` uses one bit per filtered channel:

- bit 0 -> filtered channel 0
- bit 1 -> filtered channel 1
- etc.

When enabled, logs are emitted as `raw=<input> filtered=<output>`.

## Devicetree Example

```dts
/ {
	adc_filtered0: adc-filter {
		compatible = "zephyr,adc-filter";
		status = "okay";
		#io-channel-cells = <1>;

		/* Expose filtered channel 0 from hardware ADC channel 2 */
		io-channels = <&adc 2>;

		/* Optional filters */
		median-window = <5>;
		iir-alpha-num = <1>;
		iir-alpha-den = <4>;
		debug-channel-mask = <1>;

		#address-cells = <1>;
		#size-cells = <0>;

		/* Required so ADC_DT_SPEC + adc-keys can configure the channel */
		channel@0 {
			reg = <0>;
			zephyr,gain = "ADC_GAIN_1_6";
			zephyr,reference = "ADC_REF_INTERNAL";
			zephyr,acquisition-time = <ADC_ACQ_TIME_DEFAULT>;
			zephyr,resolution = <12>;
		};
	};

	buttons0: buttons0 {
		compatible = "adc-keys";
		io-channels = <&adc_filtered0 0>;
		keyup-threshold-mv = <0>;
		sample-period-ms = <20>;

		key_0 {
			zephyr,code = <INPUT_KEY_0>;
			press-thresholds-mv = <600>;
		};
	};
};
```

## Notes For Noisy ADC Keys

- Median (`3` or `5`) is usually the best first step against switch bounce and spikes.
- Add IIR smoothing if thresholds are still jittery.
- Start with small windows to keep response latency low.


zephyr_library()

if (CONFIG_ZEPHYR_ADC_FILTER)

  zephyr_include_directories(include)
  zephyr_library_sources(src/adc_filter.c)

endif()

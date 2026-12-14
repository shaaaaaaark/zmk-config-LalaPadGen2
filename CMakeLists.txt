if(CONFIG_IQS9151_PROBE)
  zephyr_library_named(iqs9151_probe)
  zephyr_library_sources(src/iqs9151_probe.c)
endif()

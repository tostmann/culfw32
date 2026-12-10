idf_component_register(
    SRCS         "src/fastrf_cfg.cpp"
                 "src/fastrf_rf.cpp"
    INCLUDE_DIRS "include"
    REQUIRES     rf_protocol rf_stats cc1101_driver freertos esp_timer
    PRIV_REQUIRES fband
)

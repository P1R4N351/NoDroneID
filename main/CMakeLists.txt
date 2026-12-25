idf_component_register(SRCS "app_main.c" "droneid/droneid_tables.c" "droneid/droneid_phy.c"
                       INCLUDE_DIRS "." "droneid"
                       REQUIRES esp_sdr sdr_os esp_timer heap freertos)

set_source_files_properties(droneid/droneid_tables.c droneid/droneid_phy.c
                            PROPERTIES COMPILE_OPTIONS "-O2;-Wall;-Wextra;-Werror")
set_source_files_properties(droneid/droneid_phy.c
                            PROPERTIES COMPILE_DEFINITIONS "DRONEID_RX_ONLY=1")

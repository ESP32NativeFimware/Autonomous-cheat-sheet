idf_component_register(SRCS "main.c" "lcd1602_i2c.c"
                       INCLUDE_DIRS "."
                       EMBED_TXTFILES "index.html"
                       REQUIRES esp_wifi nvs_flash driver lwip fatfs sdmmc)
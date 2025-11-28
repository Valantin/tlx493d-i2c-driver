# SPDX-License-Identifier: Apache-2.0
zephyr_library()

zephyr_library_sources(
    tlx493d.c
)

zephyr_library_sources_ifdef(CONFIG_TLX493D_I2C_TRIGGER tlx493d_trigger.c)
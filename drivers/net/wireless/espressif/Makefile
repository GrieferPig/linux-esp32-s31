# SPDX-License-Identifier: GPL-2.0-only
obj-$(CONFIG_ESP32S31_WIFI) += esp32s31_wifi.o
esp32s31_wifi-y := esp32s31_softmac.o

# RX buffering and ACK submission are throughput critical.
CFLAGS_esp32s31_softmac.o += -Os

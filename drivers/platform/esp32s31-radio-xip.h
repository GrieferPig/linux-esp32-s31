/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef ESP32S31_RADIO_XIP_H
#define ESP32S31_RADIO_XIP_H

#define S31_XIP_MAP_BASE 0xbe000000U
#define S31_XIP_MAP_PHYS 0x40000000U
#define S31_XIP_MAP_SIZE 0x400000U
#define S31_XIP_FLASH_MAP_SIZE 0x1000000U
#define S31_XIP_RAM_SIZE 40960U
#define S31_XIP_WPAN_RAM_BASE 0x2f07b000U
#define S31_XIP_WPAN_RAM_SIZE 0x1000U
#define S31_XIP_WIFI_IRAM_BASE 0xbe420000U
#define S31_XIP_WIFI_IRAM_PHYS 0x2f015000U
#define S31_XIP_WIFI_IRAM_CAPACITY 0x11800U
#define S31_XIP_WIFI_IRAM_MAP_SIZE 0x12000U
#define S31_HOT_SRAM_BASE 0xbe440000U
#define S31_HOT_SRAM_PHYS 0x2f06b000U
#define S31_HOT_SRAM_SIZE 0x10000U

#define S31P_MAGIC 0x50313353U /* S31P, little-endian */
#define S31P_VERSION 1U
#define S31P_HEADER_SIZE 4096U
#define S31P_NAME_SIZE 48U
#define S31P_GENERATION_SIZE 32U

enum s31p_segment_id {
	S31P_TEXT, S31P_RODATA, S31P_IRAM, S31P_DATA, S31P_BSS,
	S31P_SEGMENTS,
};

struct s31p_segment {
	__le32 file_offset, vaddr, size;
};

struct s31p_symbol {
	__le32 addr;
	char name[S31P_NAME_SIZE];
};

struct s31p_header {
	__le32 magic, version, role, image_size, header_crc, body_crc;
	__le32 export_count, import_count, vectors_va;
	u8 generation[S31P_GENERATION_SIZE];
	struct s31p_segment segments[S31P_SEGMENTS];
	struct s31p_symbol symbols[];
};

int esp32s31_radio_xip_map(unsigned long addr, u32 flash_offset, size_t size,
			  bool executable);
void esp32s31_radio_xip_unmap(unsigned long addr, size_t size);
void *esp32s31_radio_wifi_iram_get(void);

static inline bool s31_xip_range(u32 offset, u32 size, u32 capacity)
{
	return offset <= capacity && size <= capacity - offset;
}
#endif

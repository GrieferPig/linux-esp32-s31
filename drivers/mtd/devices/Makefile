# SPDX-License-Identifier: GPL-2.0
#
# linux/drivers/mtd/devices/Makefile
#

obj-$(CONFIG_MTD_DOCG3)		+= docg3.o
obj-$(CONFIG_MTD_SLRAM)		+= slram.o
obj-$(CONFIG_MTD_PHRAM)		+= phram.o
obj-$(CONFIG_MTD_PMC551)	+= pmc551.o
obj-$(CONFIG_MTD_MS02NV)	+= ms02-nv.o
obj-$(CONFIG_MTD_MTDRAM)	+= mtdram.o
obj-$(CONFIG_MTD_BLOCK2MTD)	+= block2mtd.o
obj-$(CONFIG_MTD_DATAFLASH)	+= mtd_dataflash.o
obj-$(CONFIG_MTD_MCHP23K256)	+= mchp23k256.o
obj-$(CONFIG_MTD_MCHP48L640)	+= mchp48l640.o
obj-$(CONFIG_MTD_SPEAR_SMI)	+= spear_smi.o
obj-$(CONFIG_MTD_SST25L)	+= sst25l.o
obj-$(CONFIG_MTD_BCM47XXSFLASH)	+= bcm47xxsflash.o
obj-$(CONFIG_MTD_ST_SPI_FSM)    += st_spi_fsm.o
obj-$(CONFIG_MTD_POWERNV_FLASH)	+= powernv_flash.o
obj-$(CONFIG_MTD_INTEL_DG)	+= mtd_intel_dg.o
obj-$(CONFIG_MTD_ESP32S31_FLASH)	+= esp32s31_flash.o
obj-$(CONFIG_MTD_ESP32P4_FLASH)		+= esp32p4_flash.o


CFLAGS_docg3.o			+= -I$(src)

# The command worker runs from a retained 4 KiB SRAM page when XIP is stopped.
# Link the blob freestanding with no unresolved relocations or runtime helpers.
ifeq ($(CONFIG_MTD_ESP32P4_FLASH),y)
targets += p4-ram-worker.elf p4-ram-worker.bin
quiet_cmd_p4_nor_ram = P4NOR   $@
      cmd_p4_nor_ram = $(CC) -march=rv32imac_zicsr_zifencei -mabi=ilp32 \
	-mno-relax -msmall-data-limit=0 -Os -ffreestanding -fno-pic \
	-fno-builtin -fno-stack-protector -fno-unwind-tables -nostdlib \
	-Wl,--no-relax,--build-id=none -T $(src)/p4-ram-worker.lds \
	-o $@ $(src)/p4-ram-entry.S $(src)/p4-ram-worker.c

$(obj)/p4-ram-worker.elf: $(src)/p4-ram-entry.S $(src)/p4-ram-worker.c \
			  $(src)/p4-ram-worker.lds FORCE
	$(call if_changed,p4_nor_ram)

OBJCOPYFLAGS_p4-ram-worker.bin := -O binary
$(obj)/p4-ram-worker.bin: $(obj)/p4-ram-worker.elf FORCE
	$(call if_changed,objcopy)

$(obj)/esp32p4_flash.o: $(obj)/p4-ram-worker.bin
endif

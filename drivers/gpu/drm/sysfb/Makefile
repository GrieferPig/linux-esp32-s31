# SPDX-License-Identifier: GPL-2.0-only

drm_sysfb_helper-y := \
	drm_sysfb.o \
	drm_sysfb_modeset.o
drm_sysfb_helper-$(CONFIG_SCREEN_INFO) += drm_sysfb_screen_info.o
obj-$(CONFIG_DRM_SYSFB_HELPER)	+= drm_sysfb_helper.o

obj-$(CONFIG_DRM_COREBOOTDRM)	+= corebootdrm.o
obj-$(CONFIG_DRM_EFIDRM)	+= efidrm.o
obj-$(CONFIG_DRM_OFDRM)		+= ofdrm.o
obj-$(CONFIG_DRM_SIMPLEDRM)	+= simpledrm.o
# built in only (no exports from a file that cannot include kernel headers)
ifeq ($(CONFIG_DRM_SIMPLEDRM)$(CONFIG_ARM)$(CONFIG_KERNEL_MODE_NEON),yyy)
obj-y				+= simpledrm_neon.o
CFLAGS_simpledrm_neon.o		+= $(CC_FLAGS_FPU)
CFLAGS_REMOVE_simpledrm_neon.o	+= -mgeneral-regs-only
endif
obj-$(CONFIG_DRM_VESADRM)	+= vesadrm.o

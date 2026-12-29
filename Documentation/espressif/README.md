# Espressif Linux 6.18 developer preview

The `v6.18-esp32-s31-driver-cleanup` branch supports two RV32 targets for
hardware evaluation and driver development. Interfaces and image layouts
may change between commits.

| Target | Kernel configuration | Execution mode |
| --- | --- | --- |
| ESP32-S31 | `esp32s31_defconfig` | Supervisor mode with OpenSBI and Sv32 |
| ESP32-P4 | `esp32p4_defconfig` | Machine mode with the P4 MMU |

## Device trees

Use a board DTB that matches the kernel and bootloader. The S31 generic
DTBs `esp32s31.dtb` and `esp32s31_generic.dtb` share the same hardware
description. The latter includes overlay symbols. The separate
`esp32s31-generic.dtb` enables radio, Wi-Fi, Bluetooth and WPAN.

The S31 base device tree already enables the LP core. Remove
`esp32s31-overlay-lp.dtbo` from image manifests and runtime overlay lists.
The LP core still requires matching firmware.

P4 Pico and WiFi6 Dev Kit share peripheral defaults. Panel wiring, camera
connections and flash sizes remain board-specific.

## Compatibility

These builds are for evaluation. Rebuild external modules against the
matching kernel headers. Native radio clients using
`rt_mutex_lock_kthread_until()` should use
`rt_mutex_lock_kthread_until_cancel(lock, deadline, NULL)`.

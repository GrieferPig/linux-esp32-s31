.. SPDX-License-Identifier: GPL-2.0-only

===================================
Apple T8020 Lightning USB host mode
===================================

The Lightning port of the A12 iPhones is a USB device by default. While a
supported accessory is attached, the ``apple-t8020`` module switches it to
host mode. It works on ports wired to a CBTL1612 and a FAN53740.

Supported accessories, by Digital ID:

``11 f0``
  Lightning Camera Adapter, with or without external power. Without it the
  phone's battery supplies the adapter and what is plugged into it.

``08 f1``
  Lightning to USB-C lead of RODE audio interfaces. It runs from the 3.3 V
  accessory supply and is refused when the lead has VBUS.

Anything else leaves the port in device mode. Cables to a computer
(``10 xx``) are never switched. The driver leaves charging policy to the
SMC.

Automatic sessions
==================

The port is checked once a second. A known accessory starts a session,
which takes DWC2 and its gadget away from a computer connection that no
longer exists. The session ends when the accessory is unplugged or a check
of the route, the supply or the battery fails. Then DWC2 and its configfs
gadget come back. Each plug starts at most one session.

Manual control
==============

``/sys/class/usb_role/apple-t8020-role-switch/role`` shows the current role.
Writing ``device`` ends a session; the port then stays in device mode until
the next plug. Writing ``host`` starts a session again. This needs an idle
gadget: check that the UDC is ``not attached`` and write an empty line to the
gadget's configfs UDC file first. The write returns once the host controllers
are bound. Devices appear later.

The role reads ``none`` if the port could not be restored. Look at the kernel
log, and leave the accessory unplugged if its supply could not be switched
off.

Limits
======

System sleep is refused during a session. On the iPhone XR, sleep with both
root hubs suspended reset the phone. Avoid direct reads of the controller
registers: late EHCI accesses have caused an SError on the XS.

A watchdog holds the accessory supply in reset if the checks stall for five
seconds. A kernel lockup can prevent software recovery.

Tested on the iPhone XS with a powered Camera Adapter, and on the iPhone XR
with a powered and an unpowered one and the RODE lead. The XR charges during
a session. The XS Max has the same wiring and was not tested.

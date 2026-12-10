.. SPDX-License-Identifier: GPL-2.0

Apple M2 scaler driver
======================

The M2 scaler of the Apple S8000 (A9) is a memory-to-memory scaler, colour
space converter and rotator. Its driver places the picture in the destination
with the ``V4L2_SEL_TGT_COMPOSE`` selection target; the rest of the
destination is left as it is, unless the fill below is on.

Besides the rotation, flip and colour controls, ``V4L2_CID_SHARPNESS`` goes
from -100 to 100: positive values sharpen through the scaling filters,
negative ones blur, and 0 leaves the filters as plain scaling filters.

Private controls
----------------

``V4L2_CID_APPLE_MSR_FILL (boolean)``
    Fill the destination outside the compose rectangle with the colour of
    ``V4L2_CID_BG_COLOR``, for letterboxing. The ``V4L2_SEL_TGT_COMPOSE_PADDED``
    target then covers the whole destination. Packed 4:2:2 destinations (YUYV,
    Y210) cannot be filled; for them the control has no effect. Off by
    default.

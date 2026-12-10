.. SPDX-License-Identifier: GPL-2.0

Apple M2 scaler driver
======================

The M2 scaler of the Apple T7000 (A8) and S8000 (A9) is a memory-to-memory
scaler, colour space converter and rotator. The A8's has no colour manager:
it lacks the fill, the histogram and the curve controls below, and
``V4L2_COLORFX_SOLARIZATION``. Its driver places the picture in the destination
with the ``V4L2_SEL_TGT_COMPOSE`` selection target; the rest of the
destination is left as it is, unless the fill below is on.

Besides the rotation, flip and colour controls, ``V4L2_CID_SHARPNESS`` goes
from -100 to 100: positive values sharpen through the scaling filters,
negative ones blur, and 0 leaves the filters as plain scaling filters.

The block's colour manager applies a curve to R, G and B after scaling,
before the colour conversion and the other effects; YCbCr sources are
converted to RGB for it. ``V4L2_CID_GAMMA`` (10 to 1000, 100 by default) maps
each component ``x`` to ``x ^ (100 / gamma)``, ``V4L2_COLORFX_SOLARIZATION``
then inverts the components above one half, and
``V4L2_CID_APPLE_MSR_TONE_CURVE`` comes last. Colours of a YCbCr source that
lie outside the RGB gamut have negative components, which the curve mirrors
(``f(-x) = -f(x)``) before they are clipped to 0.

Private controls
----------------

``V4L2_CID_APPLE_MSR_FILL (boolean)``
    Fill the destination outside the compose rectangle with the colour of
    ``V4L2_CID_BG_COLOR``, for letterboxing. The ``V4L2_SEL_TGT_COMPOSE_PADDED``
    target then covers the whole destination. Packed 4:2:2 destinations (YUYV,
    Y210) cannot be filled; for them the control has no effect. Off by
    default.

``V4L2_CID_APPLE_MSR_TONE_CURVE (__u16 array[1024])``
    The last stage of the colour manager's curve: element ``i`` is the
    10-bit output for the 10-bit input ``i``, with linear interpolation in
    between. The default is the identity, ``i`` for element ``i``; values go
    up to 1023.

``V4L2_CID_APPLE_MSR_HISTOGRAM_MODE (menu)``
    Count a histogram of the destination as the block writes it, after
    scaling, colour conversion and the effects. The channels are Y, Cb and
    Cr for YCbCr destinations, R, G and B for RGB ones whatever their byte
    order, and Y alone for greyscale. Samples are counted as 10-bit values,
    chroma at the destination's chroma resolution.

.. flat-table::
    :header-rows:  0
    :stub-columns: 0

    * - ``V4L2_APPLE_MSR_HISTOGRAM_OFF``
      - No histogram. This is the default.
    * - ``V4L2_APPLE_MSR_HISTOGRAM_64_BINS``
      - 64 bins per channel, bin ``i`` counting the values ``16 * i`` to
        ``16 * i + 15``.
    * - ``V4L2_APPLE_MSR_HISTOGRAM_9_BINS``
      - 9 bins per channel, split by ``V4L2_CID_APPLE_MSR_HISTOGRAM_EDGES``.

``V4L2_CID_APPLE_MSR_HISTOGRAM_EDGES (__u16 array[8])``
    The bin edges of ``V4L2_APPLE_MSR_HISTOGRAM_9_BINS``: bin ``i`` counts
    the values above edge ``i - 1`` up to and including edge ``i``, bin 8
    those above edge 7. The edges are 10-bit values and should rise. The
    default splits the values into nearly equal parts.

``V4L2_CID_APPLE_MSR_HISTOGRAM_WINDOW (struct v4l2_rect)``
    The part of the picture that is counted, relative to the top-left
    corner of the compose rectangle; it is clipped to the picture. The fill
    of ``V4L2_CID_APPLE_MSR_FILL`` is never counted. The default covers the
    whole picture.

``V4L2_CID_APPLE_MSR_HISTOGRAM (__u32 array[3][64])``
    Read-only. The histogram of the last frame this file handle's jobs
    completed, one row of 64 counts per channel; with 9 bins the rest of
    each row is 0, as are the rows of channels the destination does not
    have. To match a histogram to a frame, read it after dequeuing that
    frame's capture buffer while no other job is queued.

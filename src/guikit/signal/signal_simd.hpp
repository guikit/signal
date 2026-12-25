#pragma once

#include "keel/core.h"

namespace guikit::signal::detail {

#if defined(GUIKIT_SIGNAL_WITH_HIGHWAY) && GUIKIT_SIGNAL_WITH_HIGHWAY

void RenderSonarEchoPixelsHwy(
    const keel::f32* normRange,
    const keel::f32* beamIdxF,
    keel::usize pixelCount,
    const keel::f32* persistentGrid,
    keel::u32 numBeams,
    keel::u32 numRangeBins,
    keel::f32 tvgAmount,
    keel::f32 gainLinear,
    keel::f32 clutterThresh,
    const keel::u32* lutAbgr256,
    keel::u32 bgAbgr,
    keel::u32* outPixels
) noexcept;

void RenderWaterfallRowHwy(
    const keel::f32* srcRow,
    keel::u32 numBins,
    keel::u32 fbW,
    keel::f32 xMinNorm,
    keel::f32 xSpanNorm,
    keel::f32 gainDb,
    keel::f32 dbFloor,
    keel::f32 invDbSpan,
    keel::f32 thresholdGateDb,
    keel::f32 gateSuppression,
    keel::f32 gamma,
    const keel::u32* lutAbgr256,
    keel::u32* dstRow
) noexcept;

#endif // GUIKIT_SIGNAL_WITH_HIGHWAY

} // namespace guikit::signal::detail

#if defined(GUIKIT_SIGNAL_WITH_HIGHWAY) && GUIKIT_SIGNAL_WITH_HIGHWAY

#include "guikit/signal/signal_simd.hpp"
#include "keel/math.h"

#undef HWY_TARGET_INCLUDE
#define HWY_TARGET_INCLUDE "guikit/signal/signal_highway.cpp"
#include <hwy/foreach_target.h>
#include <hwy/highway.h>

HWY_BEFORE_NAMESPACE();
namespace guikit::signal::detail::HWY_NAMESPACE {

namespace hn = hwy::HWY_NAMESPACE;

void RenderSonarEchoPixelsImpl(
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
) {
    if (!normRange || !beamIdxF || !persistentGrid || !lutAbgr256 || !outPixels) return;
    if (numBeams == 0u || numRangeBins == 0u || pixelCount == 0u) return;

    const keel::f32 maxBeamF = keel::as<keel::f32>(numBeams - 1u);
    const keel::f32 maxBinF = keel::as<keel::f32>(numRangeBins - 1u);
    const keel::f32 invThreshSpan = 1.0f / keel::max(0.05f, 1.0f - clutterThresh);

    keel::usize i = 0u;
#if HWY_TARGET != HWY_SCALAR
    const keel::i32 numBinsI = keel::as<keel::i32>(numRangeBins);
    const keel::i32 maxBeamI = keel::as<keel::i32>(numBeams - 1u);
    const keel::i32 maxBinI = keel::as<keel::i32>(numRangeBins - 1u);
    const hn::ScalableTag<keel::f32> df;
    const hn::Rebind<keel::i32, decltype(df)> di32;
    const hn::Rebind<keel::u32, decltype(df)> du32;
    const keel::usize lanes = hn::Lanes(df);

    const auto vzero = hn::Zero(df);
    const auto vone = hn::Set(df, 1.0f);
    const auto v255f = hn::Set(df, 255.0f);
    const auto vmaxBinF = hn::Set(df, maxBinF);
    const auto vmaxBeamF = hn::Set(df, maxBeamF);
    const auto vnumBinsI = hn::Set(di32, numBinsI);
    const auto vmaxBeamI = hn::Set(di32, maxBeamI);
    const auto vmaxBinI = hn::Set(di32, maxBinI);
    const auto viOne = hn::Set(di32, 1);
    const auto vtvgAmt = hn::Set(df, tvgAmount);
    const auto vtvgLin = hn::Set(df, 1.35f);
    const auto vtvgSqrt = hn::Set(df, 0.55f);
    const auto vgain = hn::Set(df, gainLinear);
    const auto vthresh = hn::Set(df, clutterThresh);
    const auto vinvThreshSpan = hn::Set(df, invThreshSpan);
    const auto vbg = hn::Set(du32, bgAbgr);

    for (; i + lanes <= pixelCount; i += lanes) {
        const auto vrNorm = hn::LoadU(df, normRange + i);
        const auto vinside = hn::Ge(vrNorm, vzero);
        if (hn::AllTrue(df, hn::Not(vinside))) {
            hn::StoreU(vbg, du32, outPixels + i);
            continue;
        }

        const auto vbFloat = hn::Clamp(hn::LoadU(df, beamIdxF + i), vzero, vmaxBeamF);
        const auto vrSafe = hn::Clamp(vrNorm, vzero, vone);
        const auto vrFloat = hn::Mul(vrSafe, vmaxBinF);

        const auto vb0 = hn::ConvertTo(di32, hn::Floor(vbFloat));
        const auto vr0 = hn::ConvertTo(di32, hn::Floor(vrFloat));
        const auto vb1 = hn::Min(vmaxBeamI, hn::Add(vb0, viOne));
        const auto vr1 = hn::Min(vmaxBinI, hn::Add(vr0, viOne));

        const auto vfb = hn::Sub(vbFloat, hn::ConvertTo(df, vb0));
        const auto vfr = hn::Sub(vrFloat, hn::ConvertTo(df, vr0));

        const auto vrow0 = hn::Mul(vb0, vnumBinsI);
        const auto vrow1 = hn::Mul(vb1, vnumBinsI);

        const auto v00 = hn::GatherIndex(df, persistentGrid, hn::Add(vrow0, vr0));
        const auto v01 = hn::GatherIndex(df, persistentGrid, hn::Add(vrow0, vr1));
        const auto v10 = hn::GatherIndex(df, persistentGrid, hn::Add(vrow1, vr0));
        const auto v11 = hn::GatherIndex(df, persistentGrid, hn::Add(vrow1, vr1));

        const auto v0 = hn::Add(v00, hn::Mul(vfr, hn::Sub(v01, v00)));
        const auto v1 = hn::Add(v10, hn::Mul(vfr, hn::Sub(v11, v10)));
        const auto vraw = hn::Add(v0, hn::Mul(vfb, hn::Sub(v1, v0)));

        const auto vtvg = hn::Add(vone, hn::Mul(vtvgAmt, hn::Add(hn::Mul(vtvgLin, vrSafe), hn::Mul(vtvgSqrt, hn::Sqrt(vrSafe)))));
        const auto vval = hn::Mul(hn::Mul(vraw, vtvg), vgain);
        const auto vecho = hn::Clamp(hn::Mul(hn::Max(vzero, hn::Sub(vval, vthresh)), vinvThreshSpan), vzero, vone);
        const auto vlutIdx = hn::ConvertTo(di32, hn::Clamp(hn::Mul(vecho, v255f), vzero, v255f));
        const auto vcol = hn::GatherIndex(du32, lutAbgr256, vlutIdx);
        hn::StoreU(hn::IfThenElse(hn::RebindMask(du32, vinside), vcol, vbg), du32, outPixels + i);
    }
#endif
    for (; i < pixelCount; ++i) {
        const keel::f32 rNorm = normRange[i];
        if (rNorm < 0.0f) {
            outPixels[i] = bgAbgr;
            continue;
        }
        const keel::f32 rSafe = keel::clamp(rNorm, 0.0f, 1.0f);
        const keel::f32 bFloat = keel::clamp(beamIdxF[i], 0.0f, maxBeamF);
        const keel::f32 rFloat = rSafe * maxBinF;
        const keel::u32 b0 = keel::as<keel::u32>(bFloat);
        const keel::u32 b1 = keel::min(numBeams - 1u, b0 + 1u);
        const keel::f32 fb = bFloat - keel::as<keel::f32>(b0);
        const keel::u32 r0 = keel::as<keel::u32>(rFloat);
        const keel::u32 r1 = keel::min(numRangeBins - 1u, r0 + 1u);
        const keel::f32 fr = rFloat - keel::as<keel::f32>(r0);

        const keel::f32 v00 = persistentGrid[b0 * numRangeBins + r0];
        const keel::f32 v01 = persistentGrid[b0 * numRangeBins + r1];
        const keel::f32 v10 = persistentGrid[b1 * numRangeBins + r0];
        const keel::f32 v11 = persistentGrid[b1 * numRangeBins + r1];
        const keel::f32 v0 = v00 + fr * (v01 - v00);
        const keel::f32 v1 = v10 + fr * (v11 - v10);
        const keel::f32 raw = v0 + fb * (v1 - v0);

        const keel::f32 tvgBoost = 1.0f + tvgAmount * (1.35f * rSafe + 0.55f * keel::sqrt(rSafe));
        const keel::f32 val = raw * tvgBoost * gainLinear;
        const keel::f32 echo = (val <= clutterThresh)
            ? 0.0f
            : keel::clamp((val - clutterThresh) * invThreshSpan, 0.0f, 1.0f);
        const keel::usize idx = keel::as<keel::usize>(keel::clamp(echo * 255.0f, 0.0f, 255.0f));
        outPixels[i] = lutAbgr256[idx];
    }
}

void RenderWaterfallRowImpl(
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
) {
    if (!srcRow || !lutAbgr256 || !dstRow || numBins == 0u || fbW == 0u) return;
    const keel::f32 invW = 1.0f / keel::as<keel::f32>(keel::max(1u, fbW - 1u));
    const keel::f32 maxBinF = keel::as<keel::f32>(numBins - 1u);
    const bool useGate = gateSuppression > 0.001f;
    const bool unitGamma = keel::abs(gamma - 1.0f) < 0.005f;

    keel::u32 px = 0u;
#if HWY_TARGET != HWY_SCALAR
    if (!useGate && unitGamma) {
        const hn::ScalableTag<keel::f32> df;
        const hn::Rebind<keel::i32, decltype(df)> di32;
        const hn::Rebind<keel::u32, decltype(df)> du32;
        const keel::u32 lanes = keel::as<keel::u32>(hn::Lanes(df));
        const auto vzero = hn::Zero(df);
        const auto vone = hn::Set(df, 1.0f);
        const auto v255f = hn::Set(df, 255.0f);
        const auto vxMin = hn::Set(df, xMinNorm);
        const auto vxSpan = hn::Set(df, xSpanNorm);
        const auto vinvW = hn::Set(df, invW);
        const auto vmaxBinF = hn::Set(df, maxBinF);
        const auto vgain = hn::Set(df, gainDb);
        const auto vfloor = hn::Set(df, dbFloor);
        const auto vinvSpan = hn::Set(df, invDbSpan);
        const auto vIota = hn::ConvertTo(df, hn::Iota(di32, 0));

        const auto vmaxBinI = hn::Set(di32, keel::as<keel::i32>(numBins - 1u));
        const auto vzeroI = hn::Zero(di32);

        for (; px + lanes <= fbW; px += lanes) {
            const auto vx = hn::Add(hn::Set(df, keel::as<keel::f32>(px)), vIota);
            const auto vu = hn::Add(vxMin, hn::Mul(hn::Mul(vx, vinvW), vxSpan));
            const auto vbin = hn::Clamp(hn::NearestInt(hn::Mul(vu, vmaxBinF)), vzeroI, vmaxBinI);
            const auto vdb = hn::Add(hn::GatherIndex(df, srcRow, vbin), vgain);
            const auto vnorm = hn::Clamp(hn::Mul(hn::Sub(vdb, vfloor), vinvSpan), vzero, vone);
            const auto vlutIdx = hn::ConvertTo(di32, hn::Clamp(hn::Mul(vnorm, v255f), vzero, v255f));
            hn::StoreU(hn::GatherIndex(du32, lutAbgr256, vlutIdx), du32, dstRow + px);
        }
    }
#endif
    for (; px < fbW; ++px) {
        const keel::f32 u = xMinNorm + (keel::as<keel::f32>(px) * invW) * xSpanNorm;
        const keel::u32 bin = keel::min(numBins - 1u, keel::round_u32(u * maxBinF));
        const keel::f32 dbVal = srcRow[bin] + gainDb;
        keel::f32 norm = keel::clamp((dbVal - dbFloor) * invDbSpan, 0.0f, 1.0f);
        if (useGate && dbVal < thresholdGateDb) {
            const keel::f32 soft = keel::clamp((dbVal - (thresholdGateDb - 10.0f)) / 10.0f, 0.0f, 1.0f);
            norm *= (1.0f - gateSuppression) + gateSuppression * (soft * 0.25f);
        }
        if (!unitGamma) {
            norm = keel::pow(norm, gamma);
        }
        const keel::usize lutIdx = keel::as<keel::usize>(keel::clamp(norm * 255.0f, 0.0f, 255.0f));
        dstRow[px] = lutAbgr256[lutIdx];
    }
}

} // namespace guikit::signal::detail::HWY_NAMESPACE
HWY_AFTER_NAMESPACE();

#if HWY_ONCE
namespace guikit::signal::detail {
namespace {
HWY_EXPORT(RenderSonarEchoPixelsImpl);
HWY_EXPORT(RenderWaterfallRowImpl);
} // namespace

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
) noexcept {
    HWY_DYNAMIC_DISPATCH(RenderSonarEchoPixelsImpl)(
        normRange, beamIdxF, pixelCount, persistentGrid, numBeams, numRangeBins,
        tvgAmount, gainLinear, clutterThresh, lutAbgr256, bgAbgr, outPixels
    );
}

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
) noexcept {
    HWY_DYNAMIC_DISPATCH(RenderWaterfallRowImpl)(
        srcRow, numBins, fbW, xMinNorm, xSpanNorm, gainDb, dbFloor, invDbSpan,
        thresholdGateDb, gateSuppression, gamma, lutAbgr256, dstRow
    );
}

} // namespace guikit::signal::detail
#endif // HWY_ONCE

#endif // GUIKIT_SIGNAL_WITH_HIGHWAY

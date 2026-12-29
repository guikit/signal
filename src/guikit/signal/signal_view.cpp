#include "guikit/signal/signal_view.hpp"
#include "guikit/backend/i_canvas.hpp"
#include "guikit/context.hpp"
#include "guikit/engine/control.hpp"
#include "guikit/engine/node.hpp"
#include "guikit/input/viewport_input.hpp"
#include "guikit/text/text_util.hpp"
#include "guikit/graphics/colormap.hpp"
#include "guikit/graphics/draw_list.hpp"
#include "keel/algo.h"
#include "keel/array.h"
#include "keel/bits.h"
#include "keel/core.h"
#include "keel/format.h"
#include "keel/math.h"
#include "keel/static_array.h"
#include "keel/string.h"

namespace guikit {

namespace {

using detail::Node;
using detail::NodeType;

constexpr keel::f32 kMinLogFreqHz = 20.0f;

struct PeakBucket {
    keel::f32 minVal{0.0f};
    keel::f32 maxVal{0.0f};
    keel::f32 rmsVal{0.0f};
};

struct WaveformPyramid {
    keel::u64 fingerprint{0};
    keel::usize sampleCount{0};
    static constexpr keel::usize kLevelCount = 4;
    static constexpr keel::StaticArray<keel::usize, kLevelCount> kBlockSizes = {64, 512, 4096, 32768};
    keel::Array<PeakBucket> levels[kLevelCount]{};
    keel::Array<PeakBucket> overview256{};

    void Build(
        keel::ArrayRef<keel::f32> samples,
        keel::u64 fp,
        keel::ArrayRef<SignalOverviewBucket> extOverview = {}
    ) {
        fingerprint = fp;
        sampleCount = samples.size();
        for (auto& lvl : levels) {
            lvl.clear();
        }
        overview256.clear();
        if (samples.empty() && extOverview.empty()) {
            return;
        }
        if (samples.empty()) {
            overview256.resize(extOverview.size());
            for (keel::usize b = 0; b < extOverview.size(); ++b) {
                overview256[b] = PeakBucket{
                    .minVal = extOverview[b].minVal,
                    .maxVal = extOverview[b].maxVal,
                    .rmsVal = extOverview[b].rmsVal
                };
            }
            return;
        }

        // Level 0 from raw samples (block size 64)
        const keel::usize b0 = kBlockSizes[0];
        const keel::usize n0 = (sampleCount + b0 - 1) / b0;
        levels[0].resize(n0);
        for (keel::usize i = 0; i < n0; ++i) {
            const keel::usize start = i * b0;
            const keel::usize end = keel::min(sampleCount, start + b0);
            keel::f32 mn = samples[start];
            keel::f32 mx = samples[start];
            keel::f64 sumSq = 0.0;
            for (keel::usize s = start; s < end; ++s) {
                const keel::f32 v = samples[s];
                if (v < mn) mn = v;
                if (v > mx) mx = v;
                sumSq += keel::as<keel::f64>(v) * keel::as<keel::f64>(v);
            }
            const keel::f32 count = keel::as<keel::f32>(end - start);
            levels[0][i] = PeakBucket{
                .minVal = mn,
                .maxVal = mx,
                .rmsVal = keel::as<keel::f32>(keel::sqrt(sumSq / keel::max(1.0f, count)))
            };
        }

        // Subsequent levels (each aggregates 8 buckets from previous level)
        for (keel::usize lvl = 1; lvl < kLevelCount; ++lvl) {
            const auto& prev = levels[lvl - 1];
            const keel::usize n = (prev.size() + 7) / 8;
            levels[lvl].resize(n);
            for (keel::usize i = 0; i < n; ++i) {
                const keel::usize start = i * 8;
                const keel::usize end = keel::min(prev.size(), start + 8);
                keel::f32 mn = prev[start].minVal;
                keel::f32 mx = prev[start].maxVal;
                keel::f64 sumSq = 0.0;
                for (keel::usize k = start; k < end; ++k) {
                    if (prev[k].minVal < mn) mn = prev[k].minVal;
                    if (prev[k].maxVal > mx) mx = prev[k].maxVal;
                    sumSq += keel::as<keel::f64>(prev[k].rmsVal) * keel::as<keel::f64>(prev[k].rmsVal);
                }
                const keel::f32 cnt = keel::as<keel::f32>(end - start);
                levels[lvl][i] = PeakBucket{
                    .minVal = mn,
                    .maxVal = mx,
                    .rmsVal = keel::as<keel::f32>(keel::sqrt(sumSq / keel::max(1.0f, cnt)))
                };
            }
        }

        // Precompute 256-bin overview envelope for the top minimap navigator (or adopt external full-file overview)
        if (!extOverview.empty()) {
            overview256.resize(extOverview.size());
            for (keel::usize b = 0; b < extOverview.size(); ++b) {
                overview256[b] = PeakBucket{
                    .minVal = extOverview[b].minVal,
                    .maxVal = extOverview[b].maxVal,
                    .rmsVal = extOverview[b].rmsVal
                };
            }
        } else {
            constexpr keel::usize kOverviewBins = 256;
            overview256.resize(kOverviewBins);
            for (keel::usize b = 0; b < kOverviewBins; ++b) {
                const keel::usize s0 = (b * sampleCount) / kOverviewBins;
                const keel::usize s1 = keel::max(s0 + 1, ((b + 1) * sampleCount) / kOverviewBins);
                overview256[b] = QueryRange(samples, s0, keel::min(sampleCount, s1));
            }
        }
    }

    [[nodiscard]] PeakBucket QueryGlobalRange(
        keel::ArrayRef<keel::f32> samples,
        keel::u64 winOffsetFrames,
        keel::u64 totalFrames,
        keel::u64 g0,
        keel::u64 g1
    ) const noexcept {
        if (g1 <= g0) {
            g1 = g0 + 1u;
        }
        const keel::u64 winEnd = winOffsetFrames + keel::as<keel::u64>(samples.size());
        if (!samples.empty() && g0 >= winOffsetFrames && g1 <= winEnd) {
            return QueryRange(
                samples,
                keel::as<keel::usize>(g0 - winOffsetFrames),
                keel::as<keel::usize>(g1 - winOffsetFrames)
            );
        }
        if (!overview256.empty() && totalFrames > 0u) {
            const keel::usize bins = overview256.size();
            const keel::usize b0 = keel::min(bins - 1u, keel::as<keel::usize>((g0 * bins) / totalFrames));
            const keel::usize b1 = keel::min(bins, keel::max(b0 + 1u, keel::as<keel::usize>((g1 * bins + totalFrames - 1u) / totalFrames)));
            keel::f32 mn = overview256[b0].minVal;
            keel::f32 mx = overview256[b0].maxVal;
            keel::f64 sumSq = 0.0;
            for (keel::usize b = b0; b < b1; ++b) {
                if (overview256[b].minVal < mn) mn = overview256[b].minVal;
                if (overview256[b].maxVal > mx) mx = overview256[b].maxVal;
                sumSq += keel::as<keel::f64>(overview256[b].rmsVal) * keel::as<keel::f64>(overview256[b].rmsVal);
            }
            const keel::f32 cnt = keel::as<keel::f32>(b1 - b0);
            return PeakBucket{
                .minVal = mn,
                .maxVal = mx,
                .rmsVal = keel::as<keel::f32>(keel::sqrt(sumSq / keel::max(1.0f, cnt)))
            };
        }
        if (!samples.empty() && g1 > winOffsetFrames && g0 < winEnd) {
            const keel::u64 c0 = keel::max(g0, winOffsetFrames);
            const keel::u64 c1 = keel::min(g1, winEnd);
            return QueryRange(
                samples,
                keel::as<keel::usize>(c0 - winOffsetFrames),
                keel::as<keel::usize>(c1 - winOffsetFrames)
            );
        }
        return {};
    }

    [[nodiscard]] PeakBucket QueryRange(keel::ArrayRef<keel::f32> samples, keel::usize s0, keel::usize s1) const noexcept {
        if (samples.empty() || s0 >= samples.size()) {
            return {};
        }
        s1 = keel::min(samples.size(), keel::max(s0 + 1, s1));
        const keel::usize span = s1 - s0;

        if (span < kBlockSizes[0] * 2) {
            keel::f32 mn = samples[s0];
            keel::f32 mx = samples[s0];
            keel::f64 sumSq = 0.0;
            for (keel::usize i = s0; i < s1; ++i) {
                const keel::f32 v = samples[i];
                if (v < mn) mn = v;
                if (v > mx) mx = v;
                sumSq += keel::as<keel::f64>(v) * keel::as<keel::f64>(v);
            }
            return PeakBucket{
                .minVal = mn,
                .maxVal = mx,
                .rmsVal = keel::as<keel::f32>(keel::sqrt(sumSq / keel::as<keel::f64>(span)))
            };
        }

        keel::usize chosenLvl = 0;
        for (keel::usize lvl = kLevelCount; lvl > 0; --lvl) {
            if (span >= kBlockSizes[lvl - 1] * 2 && !levels[lvl - 1].empty()) {
                chosenLvl = lvl - 1;
                break;
            }
        }

        const keel::usize blk = kBlockSizes[chosenLvl];
        const auto& arr = levels[chosenLvl];
        const keel::usize b0 = keel::min(arr.size() - 1, s0 / blk);
        const keel::usize b1 = keel::min(arr.size(), keel::max(b0 + 1, (s1 + blk - 1) / blk));

        keel::f32 mn = arr[b0].minVal;
        keel::f32 mx = arr[b0].maxVal;
        keel::f64 sumSq = 0.0;
        for (keel::usize b = b0; b < b1; ++b) {
            if (arr[b].minVal < mn) mn = arr[b].minVal;
            if (arr[b].maxVal > mx) mx = arr[b].maxVal;
            sumSq += keel::as<keel::f64>(arr[b].rmsVal) * keel::as<keel::f64>(arr[b].rmsVal);
        }
        const keel::f32 cnt = keel::as<keel::f32>(b1 - b0);
        return PeakBucket{
            .minVal = mn,
            .maxVal = mx,
            .rmsVal = keel::as<keel::f32>(keel::sqrt(sumSq / keel::max(1.0f, cnt)))
        };
    }
};

[[nodiscard]] keel::u64 ComputeSignalFingerprint(
    keel::ArrayRef<keel::f32> samples,
    keel::f32 sampleRate,
    keel::u64 totalFrames,
    keel::u64 winOffset,
    keel::ArrayRef<SignalOverviewBucket> extOverview
) noexcept {
    keel::u64 h = keel::hash_args(samples.size(), sampleRate, totalFrames, winOffset, extOverview.size());
    if (!samples.empty()) {
        const keel::usize probes = keel::min<keel::usize>(64, samples.size());
        for (keel::usize i = 0; i < probes; ++i) {
            const keel::usize idx = (i * (samples.size() - 1)) / keel::max<keel::usize>(1, probes - 1);
            keel::hash_append(h, samples[idx]);
        }
    }
    if (!extOverview.empty()) {
        keel::hash_append(h, extOverview[0].minVal, extOverview[0].maxVal, extOverview.back().rmsVal);
    }
    return h;
}

// In-place iterative Cooley-Tukey Radix-2 FFT
void Radix2Fft(keel::Array<keel::f32>& re, keel::Array<keel::f32>& im) noexcept {
    const keel::usize n = re.size();
    if (n <= 1) return;

    // Bit-reversal permutation
    keel::usize j = 0;
    for (keel::usize i = 1; i < n; ++i) {
        keel::usize bit = n >> 1;
        while (j & bit) {
            j ^= bit;
            bit >>= 1;
        }
        j ^= bit;
        if (i < j) {
            keel::swap(re[i], re[j]);
            keel::swap(im[i], im[j]);
        }
    }

    // Butterfly stages
    for (keel::usize len = 2; len <= n; len <<= 1) {
        const keel::f32 angle = -keel::kTauF / keel::as<keel::f32>(len);
        const keel::f32 wLenRe = keel::cos(angle);
        const keel::f32 wLenIm = keel::sin(angle);
        const keel::usize half = len >> 1;

        for (keel::usize i = 0; i < n; i += len) {
            keel::f32 wRe = 1.0f;
            keel::f32 wIm = 0.0f;
            for (keel::usize k = 0; k < half; ++k) {
                const keel::usize u = i + k;
                const keel::usize v = i + k + half;
                const keel::f32 tRe = re[v] * wRe - im[v] * wIm;
                const keel::f32 tIm = re[v] * wIm + im[v] * wRe;
                re[v] = re[u] - tRe;
                im[v] = im[u] - tIm;
                re[u] += tRe;
                im[u] += tIm;

                const keel::f32 nextWRe = wRe * wLenRe - wIm * wLenIm;
                wIm = wRe * wLenIm + wIm * wLenRe;
                wRe = nextWRe;
            }
        }
    }
}

[[nodiscard]] keel::u32 SanitizeFftSize(keel::u32 requested) noexcept {
    return keel::as<keel::u32>(keel::bit_ceil(keel::as<keel::u64>(keel::clamp(requested, 256u, 8192u))));
}

void BuildFftWindow(keel::u32 n, FftWindowType type, keel::Array<keel::f32>& outWin, keel::f32& outNorm) {
    outWin.resize(n);
    keel::f64 sum = 0.0;
    const keel::f32 denom = keel::as<keel::f32>(keel::max(1u, n - 1));
    for (keel::u32 i = 0; i < n; ++i) {
        const keel::f32 phase = keel::as<keel::f32>(i) / denom;
        keel::f32 w = 1.0f;
        switch (type) {
            case FftWindowType::Hann:
                w = 0.5f * (1.0f - keel::cos(keel::kTauF * phase));
                break;
            case FftWindowType::Hamming:
                w = 0.54f - 0.46f * keel::cos(keel::kTauF * phase);
                break;
            case FftWindowType::BlackmanHarris:
                w = 0.35875f
                  - 0.48829f * keel::cos(keel::kTauF * phase)
                  + 0.14128f * keel::cos(2.0f * keel::kTauF * phase)
                  - 0.01168f * keel::cos(3.0f * keel::kTauF * phase);
                break;
            case FftWindowType::Rectangular:
                w = 1.0f;
                break;
        }
        outWin[i] = w;
        sum += keel::as<keel::f64>(w);
    }
    // Coherent gain normalization for single-sided spectrum (peak 1.0 sine -> 0 dBFS)
    outNorm = (sum > 1e-6) ? keel::as<keel::f32>(2.0 / sum) : (2.0f / keel::as<keel::f32>(n));
}

[[nodiscard]] keel::f32 NormalizedYToFreqHz(
    keel::f32 normFromBottom,
    keel::f32 minFreqHz,
    keel::f32 maxFreqHz,
    FrequencyScale scale
) noexcept {
    normFromBottom = keel::clamp(normFromBottom, 0.0f, 1.0f);
    if (scale == FrequencyScale::Logarithmic) {
        const keel::f32 safeMin = keel::max(kMinLogFreqHz, minFreqHz);
        const keel::f32 safeMax = keel::max(safeMin + 10.0f, maxFreqHz);
        return safeMin * keel::pow(safeMax / safeMin, normFromBottom);
    }
    return minFreqHz + normFromBottom * (maxFreqHz - minFreqHz);
}

[[nodiscard]] keel::f32 FreqHzToNormalizedY(
    keel::f32 freqHz,
    keel::f32 minFreqHz,
    keel::f32 maxFreqHz,
    FrequencyScale scale
) noexcept {
    if (maxFreqHz <= minFreqHz + 1e-3f) return 0.0f;
    if (scale == FrequencyScale::Logarithmic) {
        const keel::f32 safeMin = keel::max(kMinLogFreqHz, minFreqHz);
        const keel::f32 safeMax = keel::max(safeMin + 10.0f, maxFreqHz);
        const keel::f32 clamped = keel::clamp(freqHz, safeMin, safeMax);
        return keel::log(clamped / safeMin) / keel::log(safeMax / safeMin);
    }
    return keel::clamp((freqHz - minFreqHz) / (maxFreqHz - minFreqHz), 0.0f, 1.0f);
}

struct SpectrogramCache {
    static constexpr keel::u32 kTexW = 280;
    static constexpr keel::u32 kTexH = 140;

    keel::u64 signalFp{0};
    keel::f64 viewStartSec{-1.0};
    keel::f64 viewEndSec{-1.0};
    keel::f32 minFreqHz{-1.0f};
    keel::f32 maxFreqHz{-1.0f};
    keel::u32 fftSize{0};
    FftWindowType windowType{FftWindowType::Hann};
    FrequencyScale freqScale{FrequencyScale::Linear};
    Colormap colormap{Colormap::Inferno};
    keel::f32 dbFloor{0.0f};
    keel::f32 dbCeil{0.0f};
    keel::u64 dbGridGeneration{1};

    keel::Array<keel::u32> pixels{};
    keel::Array<keel::f32> stftBinsDb{}; // kTexW * halfBins cached raw STFT magnitude in dB
    bool stftValid{false};
    keel::Array<keel::f32> dbGrid{}; // kTexW * kTexH (row 0 = top / maxFreq, row kTexH-1 = bottom / minFreq)
    bool pixelsValid{false};

    // 512-slot power-of-two direct-mapped STFT column cache (reused across horizontal pans)
    static constexpr keel::usize kColCacheSlots = 512u;
    keel::u64 colCacheFp{0};
    keel::u32 colCacheFft{0};
    FftWindowType colCacheWin{FftWindowType::Hann};
    keel::i64 colCacheHop{0};
    keel::Array<keel::i64> colCacheCenterSample{};
    keel::Array<keel::f32> colCacheBinsDb{};

    // Reusable scratch buffers
    keel::Array<keel::f32> winWeights{};
    keel::f32 winNorm{1.0f};
    keel::u32 cachedWinSize{0};
    FftWindowType cachedWinType{FftWindowType::Hann};
    keel::Array<keel::f32> re{};
    keel::Array<keel::f32> im{};

    void EnsureValid(
        keel::ArrayRef<keel::f32> samples,
        keel::u64 winOffsetFrames,
        keel::u64 fp,
        keel::f32 sampleRate,
        keel::f64 startSec,
        keel::f64 endSec,
        keel::f32 fMin,
        keel::f32 fMax,
        keel::u32 reqFftSize,
        FftWindowType reqWin,
        FrequencyScale reqScale,
        Colormap reqCmap,
        keel::f32 reqFloor,
        keel::f32 reqCeil,
        bool skipCpuPixels = false
    ) {
        const keel::u32 effFft = SanitizeFftSize(reqFftSize);
        const keel::u32 halfBins = effFft / 2 + 1;
        const auto texPixelsOpt = keel::checked_mul(keel::as<keel::usize>(kTexW), keel::as<keel::usize>(kTexH));
        const auto stftCountOpt = keel::checked_mul(keel::as<keel::usize>(kTexW), keel::as<keel::usize>(halfBins));
        if (!texPixelsOpt || !stftCountOpt) {
            stftValid = false;
            pixelsValid = false;
            return;
        }
        const keel::usize texPixels = *texPixelsOpt;
        const keel::usize stftCount = *stftCountOpt;
        const keel::f32 safeFloor = keel::min(reqFloor, reqCeil - 6.0f);
        const keel::f32 safeCeil = reqCeil;

        const bool stftSame =
            stftValid &&
            signalFp == fp &&
            keel::abs(viewStartSec - startSec) < 1e-7 &&
            keel::abs(viewEndSec - endSec) < 1e-7 &&
            fftSize == effFft &&
            windowType == reqWin &&
            stftBinsDb.size() == stftCount;

        const bool geometrySame =
            stftSame &&
            keel::abs(minFreqHz - fMin) < 0.05f &&
            keel::abs(maxFreqHz - fMax) < 0.05f &&
            freqScale == reqScale &&
            dbGrid.size() == texPixels;

        const bool colorSame =
            geometrySame &&
            colormap == reqCmap &&
            keel::abs(dbFloor - safeFloor) < 0.05f &&
            keel::abs(dbCeil - safeCeil) < 0.05f &&
            (skipCpuPixels || (pixelsValid && pixels.size() == texPixels));

        if (colorSame) {
            return;
        }

        signalFp = fp;
        viewStartSec = startSec;
        viewEndSec = endSec;
        minFreqHz = fMin;
        maxFreqHz = fMax;
        fftSize = effFft;
        windowType = reqWin;
        freqScale = reqScale;
        colormap = reqCmap;
        dbFloor = safeFloor;
        dbCeil = safeCeil;

        dbGrid.resize(texPixels, -120.0f);

        if (samples.empty() || sampleRate <= 0.0f) {
            dbGridGeneration++;
            stftValid = false;
            keel::fill(dbGrid.as_mut_ref(), -120.0f);
            if (!skipCpuPixels) {
                pixels.resize(texPixels);
                const keel::u32 bgPx = SampleColormapAbgr(colormap, 0.0f);
                keel::fill(pixels.as_mut_ref(), bgPx);
                pixelsValid = true;
            } else {
                pixelsValid = false;
            }
            return;
        }

        if (!stftSame) {
            if (cachedWinSize != effFft || cachedWinType != reqWin) {
                BuildFftWindow(effFft, reqWin, winWeights, winNorm);
                cachedWinSize = effFft;
                cachedWinType = reqWin;
            }

            re.resize(effFft);
            im.resize(effFft);
            stftBinsDb.resize(stftCount);

            const keel::f64 spanSec = keel::max(1e-6, endSec - startSec);
            const keel::i64 totalSamples = keel::as<keel::i64>(samples.size());
            const keel::i64 winOffSigned = keel::as<keel::i64>(winOffsetFrames);
            const keel::i64 halfFft = keel::as<keel::i64>(effFft / 2);
            const keel::f32 winNormSq = winNorm * winNorm;
            const keel::i64 hopSamples = keel::max<keel::i64>(
                1,
                keel::round_i64((spanSec / keel::as<keel::f64>(kTexW)) * keel::as<keel::f64>(sampleRate))
            );
            const keel::usize cacheBinsTotal = kColCacheSlots * keel::as<keel::usize>(halfBins);
            if (colCacheFp != fp || colCacheFft != effFft || colCacheWin != reqWin ||
                colCacheHop != hopSamples || colCacheCenterSample.size() != kColCacheSlots ||
                colCacheBinsDb.size() != cacheBinsTotal) {
                colCacheFp = fp;
                colCacheFft = effFft;
                colCacheWin = reqWin;
                colCacheHop = hopSamples;
                colCacheCenterSample.assign(kColCacheSlots, keel::Limits<keel::i64>::kMin);
                colCacheBinsDb.resize(cacheBinsTotal);
            }

            for (keel::u32 x = 0; x < kTexW; ++x) {
                const keel::f64 colTimeSec = startSec + (keel::as<keel::f64>(x) + 0.5) / keel::as<keel::f64>(kTexW) * spanSec;
                const keel::i64 rawSample = keel::round_i64(colTimeSec * keel::as<keel::f64>(sampleRate));
                const keel::i64 gridIdx = (hopSamples > 1)
                    ? keel::round_i64(keel::as<keel::f64>(rawSample) / keel::as<keel::f64>(hopSamples))
                    : rawSample;
                const keel::i64 centerSample = gridIdx * hopSamples;
                const keel::usize slot = keel::as<keel::usize>(keel::as<keel::u64>(gridIdx) & (kColCacheSlots - 1u));

                keel::f32* colOut = stftBinsDb.data() + keel::as<keel::usize>(x) * halfBins;
                keel::f32* slotData = colCacheBinsDb.data() + slot * halfBins;
                if (colCacheCenterSample[slot] == centerSample) {
                    keel::mem_copy(colOut, slotData, keel::as<keel::usize>(halfBins) * sizeof(keel::f32));
                    continue;
                }

                const keel::i64 frameStart = centerSample - halfFft;
                for (keel::u32 k = 0; k < effFft; ++k) {
                    const keel::i64 sIdx = (frameStart + keel::as<keel::i64>(k)) - winOffSigned;
                    const keel::f32 sVal = (sIdx >= 0 && sIdx < totalSamples) ? samples[keel::as<keel::usize>(sIdx)] : 0.0f;
                    re[k] = sVal * winWeights[k];
                    im[k] = 0.0f;
                }

                Radix2Fft(re, im);

                for (keel::u32 b = 0; b < halfBins; ++b) {
                    const keel::f32 magSq = (re[b] * re[b] + im[b] * im[b]) * winNormSq;
                    slotData[b] = 10.0f * keel::log10(keel::max(1e-12f, magSq));
                }
                keel::mem_copy(colOut, slotData, keel::as<keel::usize>(halfBins) * sizeof(keel::f32));
                colCacheCenterSample[slot] = centerSample;
            }
            stftValid = true;
        }

        if (!geometrySame) {
            dbGridGeneration++;
            const keel::f32 nyquist = 0.5f * sampleRate;
            const keel::f32 maxBinF = keel::as<keel::f32>(halfBins - 1);
            const keel::f32 invNyquistBins = maxBinF / keel::max(1.0f, nyquist);

            for (keel::u32 y = 0; y < kTexH; ++y) {
                // y = 0 is top (maxFreqHz), y = kTexH - 1 is bottom (minFreqHz)
                const keel::f32 normFromBottom = 1.0f - (keel::as<keel::f32>(y) + 0.5f) / keel::as<keel::f32>(kTexH);
                const keel::f32 freq = NormalizedYToFreqHz(normFromBottom, fMin, fMax, reqScale);
                const keel::f32 binFloat = keel::clamp(freq * invNyquistBins, 0.0f, maxBinF);
                const keel::u32 b0 = keel::as<keel::u32>(binFloat);
                const keel::u32 b1 = keel::min(halfBins - 1, b0 + 1);
                const keel::f32 frac = binFloat - keel::as<keel::f32>(b0);

                keel::f32* rowOut = dbGrid.data() + keel::as<keel::usize>(y) * kTexW;
                const keel::f32* stftPtr = stftBinsDb.data();
                for (keel::u32 x = 0; x < kTexW; ++x) {
                    const keel::f32 c0 = stftPtr[b0];
                    const keel::f32 c1 = stftPtr[b1];
                    rowOut[x] = c0 + (c1 - c0) * frac;
                    stftPtr += halfBins;
                }
            }
        }

        if (skipCpuPixels) {
            pixelsValid = false;
            return;
        }

        // Map dbGrid to ABGR8888 pixels using [dbFloor, dbCeil] and active colormap
        pixels.resize(texPixels);
        const auto& lutAbgr = GetColormapLutAbgr(colormap);
        const keel::f32 invRange = 255.0f / keel::max(1.0f, safeCeil - safeFloor);
        for (keel::usize i = 0; i < dbGrid.size(); ++i) {
            const keel::usize lutIdx = keel::as<keel::usize>(keel::clamp((dbGrid[i] - safeFloor) * invRange, 0.0f, 255.0f));
            pixels[i] = lutAbgr[lutIdx];
        }
        pixelsValid = true;
    }

    [[nodiscard]] keel::f32 SampleDbAt(keel::f32 normX, keel::f32 normYFromTop) const noexcept {
        if (dbGrid.size() != keel::as<keel::usize>(kTexW * kTexH)) {
            return -120.0f;
        }
        const keel::u32 x = keel::min(kTexW - 1, keel::as<keel::u32>(keel::clamp(normX, 0.0f, 0.9999f) * keel::as<keel::f32>(kTexW)));
        const keel::u32 y = keel::min(kTexH - 1, keel::as<keel::u32>(keel::clamp(normYFromTop, 0.0f, 0.9999f) * keel::as<keel::f32>(kTexH)));
        return dbGrid[keel::as<keel::usize>(y) * kTexW + x];
    }
};

[[nodiscard]] Color BlendColorOverOpaque(Color bg, Color fg) noexcept {
    const keel::u32 a = fg.a;
    const keel::u32 invA = 255u - a;
    return Color(
        keel::as<keel::u8>((fg.r * a + bg.r * invA + 127u) / 255u),
        keel::as<keel::u8>((fg.g * a + bg.g * invA + 127u) / 255u),
        keel::as<keel::u8>((fg.b * a + bg.b * invA + 127u) / 255u),
        255
    );
}

[[nodiscard]] keel::f32 AmplitudeToNormY(keel::f32 sampleVal, keel::f32 gain, AmplitudeScale scale) noexcept {
    const keel::f32 v = sampleVal * gain;
    if (scale == AmplitudeScale::Linear) {
        return keel::clamp(0.5f - 0.5f * v, 0.0f, 1.0f);
    }
    // In dBFS mode, waveform trace remains bipolar around center 0.5, with soft logarithmic compression for low-level visibility
    return keel::clamp(0.5f - 0.5f * v, 0.0f, 1.0f);
}

struct OverviewBitmapCache {
    keel::u64 signalFp{0};
    keel::u32 width{0};
    keel::u32 height{0};
    bool isDark{true};
    keel::u32 accentAbgr{0};
    bool valid{false};
    keel::Array<keel::u32> pixels{};

    void EnsureValid(
        const WaveformPyramid& pyramid,
        keel::u64 fp,
        keel::u32 w,
        keel::u32 h,
        bool dark,
        Color accent
    ) {
        if (w == 0 || h == 0) return;
        const keel::u32 acc = PackAbgr(accent);
        if (valid && signalFp == fp && width == w && height == h && isDark == dark && accentAbgr == acc &&
            pixels.size() == keel::as<keel::usize>(w) * h) {
            return;
        }
        signalFp = fp;
        width = w;
        height = h;
        isDark = dark;
        accentAbgr = acc;
        valid = true;

        const Color bgCol = dark ? Color(8, 12, 20, 255) : Color(230, 236, 244, 255);
        const keel::u32 bgPx = PackAbgr(bgCol);
        const keel::u32 barPx = PackAbgr(BlendColorOverOpaque(bgCol, accent.WithAlpha(165)));
        pixels.assign(keel::as<keel::usize>(w) * h, bgPx);

        if (pyramid.overview256.empty()) return;
        const keel::usize bins = pyramid.overview256.size();
        const keel::f32 midY = keel::as<keel::f32>(h) * 0.5f;
        const keel::f32 halfH = keel::as<keel::f32>(h) * 0.44f;

        for (keel::u32 x = 0; x < w; ++x) {
            const keel::usize binIdx = keel::min(bins - 1, (keel::as<keel::usize>(x) * bins) / w);
            const auto& pk = pyramid.overview256[binIdx];
            const keel::f32 yMin = midY - keel::clamp(pk.maxVal, -1.0f, 1.0f) * halfH;
            const keel::f32 yMax = midY - keel::clamp(pk.minVal, -1.0f, 1.0f) * halfH;
            const keel::i32 iy0 = keel::clamp(keel::floor_i32(yMin), 0, keel::as<keel::i32>(h) - 1);
            const keel::i32 iy1 = keel::clamp(
                keel::ceil_i32(keel::max(yMin + 1.0f, yMax)),
                iy0,
                keel::as<keel::i32>(h) - 1
            );
            for (keel::i32 y = iy0; y <= iy1; ++y) {
                pixels[keel::as<keel::usize>(y) * w + x] = barPx;
            }
        }
    }
};

struct WaveformBitmapCache {
    keel::u64 signalFp{0};
    keel::f64 viewStartSec{-1.0};
    keel::f64 viewEndSec{-1.0};
    keel::f32 waveformGain{-1.0f};
    AmplitudeScale ampScale{AmplitudeScale::dBFS};
    bool showRms{true};
    bool showGrid{true};
    bool isDark{true};
    keel::u32 width{0};
    keel::u32 height{0};
    bool valid{false};
    keel::Array<keel::u32> pixels{};

    void EnsureValid(
        keel::ArrayRef<keel::f32> samples,
        keel::u64 winOffsetFrames,
        keel::u64 totalSignalFrames,
        const WaveformPyramid& pyramid,
        keel::u64 fp,
        keel::f32 sampleRate,
        keel::f64 startSec,
        keel::f64 endSec,
        keel::f32 gain,
        AmplitudeScale reqScale,
        bool reqShowRms,
        bool reqShowGrid,
        bool dark,
        keel::f64 firstMajorTime,
        keel::f64 majorTimeStep,
        keel::f32 uiScale,
        Color gridCol,
        Color subGridCol,
        Color zeroLineCol,
        keel::u32 w,
        keel::u32 h
    ) {
        if (w == 0 || h == 0) return;
        if (valid &&
            signalFp == fp &&
            width == w &&
            height == h &&
            isDark == dark &&
            showRms == reqShowRms &&
            showGrid == reqShowGrid &&
            ampScale == reqScale &&
            keel::abs(viewStartSec - startSec) < 1e-7 &&
            keel::abs(viewEndSec - endSec) < 1e-7 &&
            keel::abs(waveformGain - gain) < 1e-4f &&
            pixels.size() == keel::as<keel::usize>(w) * h) {
            return;
        }

        signalFp = fp;
        viewStartSec = startSec;
        viewEndSec = endSec;
        waveformGain = gain;
        ampScale = reqScale;
        showRms = reqShowRms;
        showGrid = reqShowGrid;
        isDark = dark;
        width = w;
        height = h;
        valid = true;

        const Color bgCol = dark ? Color(10, 14, 23, 255) : Color(252, 253, 255, 255);
        const keel::u32 bgPx = PackAbgr(bgCol);
        const keel::u32 gridPx = PackAbgr(BlendColorOverOpaque(bgCol, gridCol));
        const keel::u32 subGridPx = PackAbgr(BlendColorOverOpaque(bgCol, subGridCol));
        const keel::u32 zeroLinePx = PackAbgr(BlendColorOverOpaque(bgCol, zeroLineCol));

        pixels.assign(keel::as<keel::usize>(w) * h, bgPx);

        const keel::f64 viewSpan = keel::max(1e-6, endSec - startSec);

        // 1. Vertical time grid lines
        if (reqShowGrid && majorTimeStep > 1e-9) {
            for (keel::f64 t = firstMajorTime; t <= endSec + 1e-9; t += majorTimeStep) {
                const keel::i32 tx = keel::round_i32(((t - startSec) / viewSpan) * keel::as<keel::f64>(w));
                if (tx >= 0 && tx < keel::as<keel::i32>(w)) {
                    keel::u32* colPtr = pixels.data() + tx;
                    for (keel::u32 y = 0; y < h; ++y) {
                        *colPtr = gridPx;
                        colPtr += w;
                    }
                }
            }
        }

        // 2. Horizontal amplitude grid lines
        static constexpr keel::StaticArray<keel::f32, 5> kNormLevels = {0.9f, 0.5f, 0.0f, -0.5f, -0.9f};
        for (keel::f32 lv : kNormLevels) {
            if (!reqShowGrid && lv != 0.0f) continue;
            const keel::i32 gy = keel::clamp(
                keel::round_i32((0.5f - 0.5f * lv) * keel::as<keel::f32>(h)),
                0,
                keel::as<keel::i32>(h) - 1
            );
            keel::fill(keel::MutArrayRef<keel::u32>(pixels.data() + keel::as<keel::usize>(gy) * w, w),
                       (lv == 0.0f) ? zeroLinePx : subGridPx);
        }

        const keel::u64 effTotal = (totalSignalFrames > 0u) ? totalSignalFrames : keel::as<keel::u64>(samples.size());
        if (samples.empty() && pyramid.overview256.empty()) return;

        // 3. Pixel-column Mipmap Pyramid envelope (Peak + RMS + Clipping ticks)
        const Color peakRaw = dark ? Color(56, 189, 248, 215) : Color(2, 132, 199, 220);
        const Color rmsRaw  = dark ? Color(14, 165, 233, 255) : Color(3, 105, 161, 255);
        const keel::u32 peakPx = PackAbgr(BlendColorOverOpaque(bgCol, peakRaw));
        const keel::u32 rmsPx  = PackAbgr(rmsRaw);
        const keel::u32 clipPx = PackAbgr(Color(239, 68, 68, 255));

        const keel::f32 hf = keel::as<keel::f32>(h);
        keel::f32 prevMidY = hf * 0.5f;
        const keel::i32 clipTickH = keel::max(1, keel::round_i32(3.0f * uiScale));

        for (keel::u32 col = 0; col < w; ++col) {
            const keel::f64 t0 = startSec + (keel::as<keel::f64>(col) / keel::as<keel::f64>(w)) * viewSpan;
            const keel::f64 t1 = startSec + (keel::as<keel::f64>(col + 1) / keel::as<keel::f64>(w)) * viewSpan;
            const keel::u64 g0 = keel::as<keel::u64>(keel::clamp(t0 * sampleRate, 0.0, keel::as<keel::f64>(effTotal > 0u ? effTotal - 1u : 0u)));
            const keel::u64 g1 = keel::as<keel::u64>(keel::clamp(keel::ceil(t1 * sampleRate), keel::as<keel::f64>(g0 + 1u), keel::as<keel::f64>(keel::max<keel::u64>(1u, effTotal))));

            const PeakBucket pk = pyramid.QueryGlobalRange(samples, winOffsetFrames, effTotal, g0, g1);
            keel::f32 yTop = AmplitudeToNormY(pk.maxVal, gain, reqScale) * hf;
            keel::f32 yBot = AmplitudeToNormY(pk.minVal, gain, reqScale) * hf;
            if (yBot < yTop + 1.0f) {
                const keel::f32 avgY = 0.5f * (yTop + yBot);
                yTop = keel::min(avgY, prevMidY);
                yBot = keel::max(avgY + 1.0f, prevMidY);
                prevMidY = avgY;
            } else {
                prevMidY = 0.5f * (yTop + yBot);
            }

            const keel::i32 iy0 = keel::clamp(keel::floor_i32(yTop), 0, keel::as<keel::i32>(h) - 1);
            const keel::i32 iy1 = keel::clamp(keel::ceil_i32(yBot), iy0, keel::as<keel::i32>(h) - 1);
            for (keel::i32 y = iy0; y <= iy1; ++y) {
                pixels[keel::as<keel::usize>(y) * w + col] = peakPx;
            }

            if (reqShowRms && pk.rmsVal > 1e-4f) {
                const keel::f32 rmsTop = AmplitudeToNormY(pk.rmsVal, gain, reqScale) * hf;
                const keel::f32 rmsBot = AmplitudeToNormY(-pk.rmsVal, gain, reqScale) * hf;
                if (rmsBot > rmsTop + 1.0f) {
                    const keel::i32 ir0 = keel::clamp(keel::floor_i32(rmsTop), 0, keel::as<keel::i32>(h) - 1);
                    const keel::i32 ir1 = keel::clamp(keel::ceil_i32(rmsBot), ir0, keel::as<keel::i32>(h) - 1);
                    for (keel::i32 y = ir0; y <= ir1; ++y) {
                        pixels[keel::as<keel::usize>(y) * w + col] = rmsPx;
                    }
                }
            }

            if (pk.maxVal >= 0.999f) {
                for (keel::i32 y = 0; y < keel::min(clipTickH, keel::as<keel::i32>(h)); ++y) {
                    pixels[keel::as<keel::usize>(y) * w + col] = clipPx;
                }
            } else if (pk.minVal <= -0.999f) {
                for (keel::i32 y = keel::max(0, keel::as<keel::i32>(h) - clipTickH); y < keel::as<keel::i32>(h); ++y) {
                    pixels[keel::as<keel::usize>(y) * w + col] = clipPx;
                }
            }
        }
    }
};

struct StaticBaseLayerCache {
    keel::u64 cacheKey{0};
    keel::u32 width{0};
    keel::u32 height{0};
    keel::Array<keel::u32> pixels{};
    bool valid{false};
};

enum class DragMode : keel::u8 {
    None = 0,
    Splitter,
    OverviewPan,
    OverviewResizeLeft,
    OverviewResizeRight,
    TimeRulerScrub,
    MarkerMove,
    AmplitudeGain,
    FrequencyPan,
    ColorbarFloor,
    PlotPan,
    WaveSelectNew,
    SpecSelectNew,
    SelectResizeLeft,
    SelectResizeRight,
    SelectResizeLowFreq,
    SelectResizeHighFreq,
    SelectMoveBox
};

struct SignalViewInternalState {
    bool initialized{false};
    keel::u64 lastSignalFp{0};

    keel::f64 viewStartSec{0.0};
    keel::f64 viewEndSec{1.0};
    keel::f32 splitRatio{0.46f};
    keel::f32 waveformGain{1.0f};
    keel::f32 viewMinFreqHz{0.0f};
    keel::f32 viewMaxFreqHz{24000.0f};
    keel::f32 dbFloorOverride{0.0f};
    bool hasDbFloorOverride{false};

    keel::f64 playheadSec{0.0};
    SignalSelection selection{};
    keel::Array<SignalMarker> markers{};

    DragMode dragMode{DragMode::None};
    Vec2 dragStartMouse{0.0f, 0.0f};
    keel::f64 dragStartView0{0.0};
    keel::f64 dragStartView1{1.0};
    keel::f32 dragStartSplit{0.46f};
    keel::f32 dragStartGain{1.0f};
    keel::f32 dragStartFreq0{0.0f};
    keel::f32 dragStartFreq1{24000.0f};
    keel::f32 dragStartDbFloor{-90.0f};
    keel::f64 dragAnchorTimeSec{0.0};
    keel::f32 dragAnchorFreqHz{0.0f};
    SignalSelection dragStartSelection{};
    keel::i32 activeMarkerIdx{-1};

    keel::f64 lastClickTimeSec{-10.0};
    Vec2 lastClickPos{0.0f, 0.0f};

    WaveformPyramid pyramid{};
    SpectrogramCache specCache{};
    OverviewBitmapCache overviewCache{};
    WaveformBitmapCache waveCache{};
    StaticBaseLayerCache baseLayerCache{};

    void TrimInactiveCaches() noexcept {
        specCache.pixels = keel::Array<keel::u32>{};
        specCache.pixelsValid = false;
        specCache.stftBinsDb = keel::Array<keel::f32>{};
        specCache.stftValid = false;
        specCache.dbGrid = keel::Array<keel::f32>{};
        specCache.re = keel::Array<keel::f32>{};
        specCache.im = keel::Array<keel::f32>{};
        specCache.winWeights = keel::Array<keel::f32>{};
        specCache.cachedWinSize = 0;
        specCache.colCacheCenterSample = keel::Array<keel::i64>{};
        specCache.colCacheBinsDb = keel::Array<keel::f32>{};
        specCache.colCacheFp = 0;
        specCache.colCacheHop = 0;

        overviewCache.pixels = keel::Array<keel::u32>{};
        overviewCache.valid = false;

        waveCache.pixels = keel::Array<keel::u32>{};
        waveCache.valid = false;

        baseLayerCache.pixels = keel::Array<keel::u32>{};
        baseLayerCache.valid = false;
        baseLayerCache.cacheKey = 0;
    }
};

struct SignalViewGeometry {
    Rect controlRect{};
    Rect overviewRect{};
    Rect timeRulerRect{};
    Rect topPanelRect{};
    Rect splitterRect{};
    Rect bottomPanelRect{};

    Rect wavePlotRect{};
    Rect waveRulerRect{};
    Rect specPlotRect{};
    Rect specRulerRect{};
    Rect colorbarRect{};
};

[[nodiscard]] SignalViewGeometry ComputeSignalGeometry(
    Rect ctrlBox,
    const SignalViewOptions& opts,
    keel::f32 splitRatio
) noexcept {
    SignalViewGeometry g{};
    g.controlRect = ctrlBox;
    constexpr keel::f32 s = 1.0f;

    const keel::f32 overviewH = opts.showOverviewBar ? keel::round(26.0f * s) : 0.0f;
    const keel::f32 timeRulerH = opts.showTimeRuler ? keel::round(22.0f * s) : 0.0f;
    const bool hasWave = (opts.displayMode != SignalDisplayMode::SpectrogramOnly);
    const bool hasSpec = (opts.displayMode != SignalDisplayMode::WaveformOnly);
    const bool needLeftRuler = (hasWave && opts.showAmplitudeRuler) || (hasSpec && opts.showFrequencyRuler);
    const keel::f32 leftGutterW = needLeftRuler ? keel::round(52.0f * s) : 0.0f;
    const keel::f32 rightGutterW = (hasSpec && opts.showColorbar) ? keel::round(42.0f * s) : 0.0f;
    const keel::f32 splitterH = (hasWave && hasSpec) ? keel::round(6.0f * s) : 0.0f;

    const keel::f32 plotX = ctrlBox.x + leftGutterW;
    const keel::f32 plotW = keel::max(20.0f, ctrlBox.w - leftGutterW - rightGutterW);

    keel::f32 curY = ctrlBox.y;
    if (overviewH > 0.0f) {
        g.overviewRect = Rect(plotX, curY, plotW, overviewH);
        curY += overviewH;
    }
    if (timeRulerH > 0.0f) {
        g.timeRulerRect = Rect(plotX, curY, plotW, timeRulerH);
        curY += timeRulerH;
    }

    const keel::f32 bodyH = keel::max(20.0f, ctrlBox.Bottom() - curY);
    if (opts.displayMode == SignalDisplayMode::SpectrogramOnly) {
        g.topPanelRect = Rect(ctrlBox.x, curY, ctrlBox.w, bodyH);
        g.specPlotRect = Rect(plotX, curY, plotW, bodyH);
        g.specRulerRect = Rect(ctrlBox.x, curY, leftGutterW, bodyH);
    } else if (opts.displayMode == SignalDisplayMode::WaveformOnly) {
        g.topPanelRect = Rect(ctrlBox.x, curY, ctrlBox.w, bodyH);
        g.wavePlotRect = Rect(plotX, curY, plotW, bodyH);
        g.waveRulerRect = Rect(ctrlBox.x, curY, leftGutterW, bodyH);
    } else {
        const keel::f32 clampedRatio = keel::clamp(splitRatio, 0.0f, 1.0f);
        const keel::f32 usableH = keel::max(0.0f, bodyH - splitterH);
        const keel::f32 topH = keel::round(usableH * clampedRatio);
        const keel::f32 botH = keel::max(0.0f, usableH - topH);

        g.topPanelRect = Rect(ctrlBox.x, curY, ctrlBox.w, topH);
        g.splitterRect = Rect(ctrlBox.x, curY + topH, ctrlBox.w, splitterH);
        g.bottomPanelRect = Rect(ctrlBox.x, curY + topH + splitterH, ctrlBox.w, botH);

        const Rect topPlot(plotX, g.topPanelRect.y, plotW, g.topPanelRect.h);
        const Rect topRuler(ctrlBox.x, g.topPanelRect.y, leftGutterW, g.topPanelRect.h);
        const Rect botPlot(plotX, g.bottomPanelRect.y, plotW, g.bottomPanelRect.h);
        const Rect botRuler(ctrlBox.x, g.bottomPanelRect.y, leftGutterW, g.bottomPanelRect.h);

        if (opts.panelOrder == SignalPanelOrder::WaveformTop) {
            g.wavePlotRect = topPlot;
            g.waveRulerRect = topRuler;
            g.specPlotRect = botPlot;
            g.specRulerRect = botRuler;
        } else {
            g.specPlotRect = topPlot;
            g.specRulerRect = topRuler;
            g.wavePlotRect = botPlot;
            g.waveRulerRect = botRuler;
        }
    }

    if (rightGutterW > 0.0f) {
        g.colorbarRect = Rect(plotX + plotW, g.specPlotRect.y, rightGutterW, g.specPlotRect.h);
    }

    return g;
}

[[nodiscard]] keel::FixedString<64> FormatTimeTick(keel::f64 timeSec, keel::f64 spanSec) noexcept {
    if (timeSec < 0.0) timeSec = 0.0;
    if (spanSec >= 60.0) {
        const keel::i32 mins = keel::as<keel::i32>(timeSec / 60.0);
        const keel::f64 secs = timeSec - keel::as<keel::f64>(mins) * 60.0;
        return keel::format_fixed<64>("%d:%04.1fs", mins, secs);
    }
    if (spanSec >= 2.0) {
        return keel::format_fixed<64>("%.2fs", timeSec);
    }
    if (spanSec >= 0.05) {
        return keel::format_fixed<64>("%.1f ms", timeSec * 1000.0);
    }
    return keel::format_fixed<64>("%.3f ms", timeSec * 1000.0);
}

[[nodiscard]] keel::FixedString<32> FormatFreqTickHz(keel::f32 freqHz) noexcept {
    if (freqHz >= 1000.0f) {
        if (keel::fmod(freqHz, 1000.0f) < 1.0f) {
            return keel::format_fixed<32>("%.0fkHz", freqHz * 0.001f);
        }
        return keel::format_fixed<32>("%.1fkHz", freqHz * 0.001f);
    }
    return keel::format_fixed<32>("%.0fHz", freqHz);
}

[[nodiscard]] keel::FixedString<16> FreqToPitchNote(keel::f32 freqHz) noexcept {
    if (freqHz < 16.35f || freqHz > 16000.0f) return {};
    static constexpr keel::StaticArray<const char*, 12> kNoteNames = {
        "C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"
    };
    const keel::f32 midi = 69.0f + 12.0f * keel::log2(freqHz / 440.0f);
    const keel::i32 midiInt = keel::round_i32(midi);
    if (midiInt < 12 || midiInt > 127) return {};
    const keel::i32 noteIdx = ((midiInt % 12) + 12) % 12;
    const keel::i32 octave = (midiInt / 12) - 1;
    return keel::format_fixed<16>(" (%s%d)", kNoteNames[keel::as<keel::usize>(noteIdx)], octave);
}

[[nodiscard]] keel::f64 NiceTimeStep(keel::f64 spanSec, keel::f32 maxTicks) noexcept {
    if (spanSec <= 0.0 || maxTicks <= 1.0f) return 1.0;
    const keel::f64 raw = spanSec / keel::as<keel::f64>(maxTicks);
    const keel::f64 exp10 = keel::pow(10.0, keel::floor(keel::log10(raw)));
    const keel::f64 frac = raw / exp10;
    keel::f64 mult = 1.0;
    if (frac > 5.0) mult = 10.0;
    else if (frac > 2.5) mult = 5.0;
    else if (frac > 2.0) mult = 2.5;
    else if (frac > 1.0) mult = 2.0;
    return mult * exp10;
}

struct SignalViewPayload {
    keel::ArrayRef<keel::f32> samples{};
    SignalViewOptions opts{};
    SignalViewInternalState* state{nullptr};
    Vec2 mousePos{0.0f, 0.0f};
    bool isHovered{false};
};

} // namespace

Vec2 SignalView::Measure(
    keel::ArrayRef<keel::f32> /*samples*/,
    const SignalViewOptions& opts,
    UiSize /*size*/,
    ICanvas* /*canvas*/,
    const UiTheme& /*theme*/,
    keel::f32 availableWidth
) {
    keel::f32 defaultW = 560.0f;
    if (opts.width.IsFixed()) {
        defaultW = opts.width.Dp();
    } else if (opts.width.ResolveMode(SizeMode::Stretch) == SizeMode::Stretch && availableWidth > 0.0f) {
        defaultW = availableWidth;
    }
    const keel::f32 defaultH = opts.height.IsFixed()
        ? opts.height.Dp()
        : 340.0f;
    return {defaultW, defaultH};
}

SignalViewResponse SignalView::Run(
    Context& ctx,
    keel::ArrayRef<keel::f32> samples,
    const SignalViewOptions& opts,
    keel::CallSite loc
) {

    const Id id = ctx.MakeChildId(loc);
    const bool effectiveDisabled = opts.disabled || ctx.IsDisabled();
    const UiSize activeSize = opts.size;
    ICanvas* canvas = ctx.GetCanvas();

    auto& st = ctx.GetOrCreatePersistentState<SignalViewInternalState>(id);

    const keel::f32 sampleRate = keel::max(1.0f, opts.sampleRate);
    const keel::f32 nyquistHz = 0.5f * sampleRate;
    const keel::u64 totalFrames = (opts.totalSignalFrames > 0u)
        ? opts.totalSignalFrames
        : keel::as<keel::u64>(samples.size());
    const keel::u64 winOffsetFrames = opts.sampleWindowOffsetFrames;
    const keel::f64 totalDurationSec = (totalFrames > 0u)
        ? (keel::as<keel::f64>(totalFrames) / keel::as<keel::f64>(sampleRate))
        : 1.0;

    const keel::u64 fp = ComputeSignalFingerprint(samples, sampleRate, totalFrames, winOffsetFrames, opts.externalOverview);
    const keel::u64 totalIdentFp = keel::hash_args(sampleRate, totalFrames);
    if (!st.initialized || st.lastSignalFp != fp) {
        const bool sameRecording = st.initialized && (st.pyramid.sampleCount > 0u || !st.pyramid.overview256.empty()) &&
            (st.viewEndSec <= totalDurationSec + 1e-4) && (opts.totalSignalFrames > 0u);
        st.pyramid.Build(samples, fp, opts.externalOverview);
        if (!st.initialized || (!sameRecording && st.lastSignalFp != fp)) {
            keel::discard(totalIdentFp);
            st.viewStartSec = 0.0;
            st.viewEndSec = totalDurationSec;
            st.viewMinFreqHz = (opts.frequencyScale == FrequencyScale::Logarithmic) ? kMinLogFreqHz : 0.0f;
            st.viewMaxFreqHz = nyquistHz;
            st.playheadSec = 0.0;
            if (!st.initialized) {
                st.splitRatio = keel::clamp(opts.splitRatio, 0.0f, 1.0f);
                st.waveformGain = keel::clamp(opts.waveformGain, 0.1f, 64.0f);
                st.markers.clear();
                st.markers.push_back(SignalMarker{totalDurationSec * 0.18, "Cue 1", Color(56, 189, 248, 255)});
                st.markers.push_back(SignalMarker{totalDurationSec * 0.52, "Burst", Color(245, 158, 11, 255)});
                st.markers.push_back(SignalMarker{totalDurationSec * 0.80, "Tail",  Color(16, 185, 129, 255)});
            }
        }
        st.initialized = true;
        st.lastSignalFp = fp;
    }

    // Synchronize external bindings (before input processing)
    if (opts.splitRatioBinding && st.dragMode != DragMode::Splitter) {
        st.splitRatio = keel::clamp(*opts.splitRatioBinding, 0.0f, 1.0f);
    }
    if (opts.waveformGainBinding && st.dragMode != DragMode::AmplitudeGain) {
        st.waveformGain = keel::clamp(*opts.waveformGainBinding, 0.1f, 64.0f);
    }
    if (opts.playheadTimeSec && st.dragMode != DragMode::TimeRulerScrub) {
        st.playheadSec = keel::clamp(*opts.playheadTimeSec, 0.0, totalDurationSec);
    }
    if (opts.selection && st.dragMode == DragMode::None) {
        st.selection = *opts.selection;
    }
    if (opts.viewStartSecBinding && st.dragMode == DragMode::None) {
        st.viewStartSec = keel::clamp(*opts.viewStartSecBinding, 0.0, totalDurationSec);
    }
    if (opts.viewEndSecBinding && st.dragMode == DragMode::None) {
        st.viewEndSec = keel::clamp(*opts.viewEndSecBinding, st.viewStartSec + 1e-5, totalDurationSec);
    }
    if (opts.viewMinFreqHzBinding && st.dragMode == DragMode::None) {
        st.viewMinFreqHz = *opts.viewMinFreqHzBinding;
    }
    if (opts.viewMaxFreqHzBinding && st.dragMode == DragMode::None) {
        st.viewMaxFreqHz = *opts.viewMaxFreqHzBinding;
    }

    // Apply programmatic camera requests
    if (opts.requestResetView) {
        st.viewStartSec = 0.0;
        st.viewEndSec = totalDurationSec;
        st.viewMinFreqHz = (opts.frequencyScale == FrequencyScale::Logarithmic) ? kMinLogFreqHz : 0.0f;
        st.viewMaxFreqHz = nyquistHz;
        st.waveformGain = 1.0f;
        st.hasDbFloorOverride = false;
    }
    if (opts.requestViewStartSec.has_value()) {
        st.viewStartSec = keel::clamp(*opts.requestViewStartSec, 0.0, totalDurationSec);
    }
    if (opts.requestViewEndSec.has_value()) {
        st.viewEndSec = keel::clamp(*opts.requestViewEndSec, st.viewStartSec + 1e-5, totalDurationSec);
    }
    if (opts.requestFreqRangeHz.has_value()) {
        st.viewMinFreqHz = keel::clamp(opts.requestFreqRangeHz->x, 0.0f, nyquistHz - 10.0f);
        st.viewMaxFreqHz = keel::clamp(opts.requestFreqRangeHz->y, st.viewMinFreqHz + 10.0f, nyquistHz);
    }

    // Clamp frequency window to valid Nyquist bounds
    const keel::f32 absMinFreq = (opts.frequencyScale == FrequencyScale::Logarithmic) ? kMinLogFreqHz : 0.0f;
    st.viewMinFreqHz = keel::clamp(st.viewMinFreqHz, absMinFreq, keel::max(absMinFreq, nyquistHz - 20.0f));
    st.viewMaxFreqHz = keel::clamp(st.viewMaxFreqHz, st.viewMinFreqHz + 20.0f, nyquistHz);

    const keel::f64 minTimeSpan = keel::min(totalDurationSec, keel::max(16.0 / keel::as<keel::f64>(sampleRate), 1e-4));
    if (st.viewEndSec - st.viewStartSec < minTimeSpan) {
        st.viewEndSec = keel::min(totalDurationSec, st.viewStartSec + minTimeSpan);
        st.viewStartSec = keel::max(0.0, st.viewEndSec - minTimeSpan);
    }

    Response baseRes = ctx.Interact(id);
    SignalViewResponse res{};
    static_cast<Response&>(res) = baseRes;

    const Rect prevBounds = baseRes.rect;
    const SignalViewGeometry geom = ComputeSignalGeometry(prevBounds, opts, st.splitRatio);

    const Vec2 mouse = ctx.GetMousePos();
    const bool mouseDown = ctx.IsMouseDown();
    const bool mouseClicked = ctx.IsMouseClicked();
    const bool rightDown = false;
    const bool middleDown = false;
    const KeyModifiers mods = ctx.GetKeyModifiers();

    const keel::ListSink<SignalMarker> markerList = opts.markers
        ? opts.markers
        : keel::ListSink<SignalMarker>(st.markers);

    // Hit-test cue markers on time ruler
    keel::i32 hoveredMarker = -1;
    if (baseRes.hovered && geom.timeRulerRect.w > 0.0f && geom.timeRulerRect.Contains(mouse)) {
        const keel::f64 viewSpan = keel::max(1e-6, st.viewEndSec - st.viewStartSec);
        for (keel::usize i = 0; i < markerList.size(); ++i) {
            const keel::f32 mx = geom.timeRulerRect.x +
                keel::as<keel::f32>((markerList[i].timeSec - st.viewStartSec) / viewSpan) * geom.timeRulerRect.w;
            if (keel::abs(mouse.x - mx) <= 7.0f) {
                hoveredMarker = keel::as<keel::i32>(i);
                break;
            }
        }
    }
    res.hoveredMarkerIndex = hoveredMarker;

    // Interactive Input Processing
    if (!effectiveDisabled && prevBounds.w > 0.0f && prevBounds.h > 0.0f) {
        keel::f64 viewSpan = keel::max(1e-6, st.viewEndSec - st.viewStartSec);

        // 0. Unified Horizontal Time Zoom & Pan (2-finger pinch/pan, plain wheel, and zoom shortcuts)
        {
            const keel::f32 plotX = geom.wavePlotRect.w > 0.0f ? geom.wavePlotRect.x : geom.specPlotRect.x;
            const keel::f32 plotW = keel::max(1.0f, geom.wavePlotRect.w > 0.0f ? geom.wavePlotRect.w : geom.specPlotRect.w);
            const bool timeWheelHover = baseRes.hovered && !mods.IsPrimary() &&
                !geom.waveRulerRect.Contains(mouse) &&
                !geom.specRulerRect.Contains(mouse) &&
                !geom.colorbarRect.Contains(mouse) &&
                (geom.wavePlotRect.Contains(mouse) || geom.specPlotRect.Contains(mouse) ||
                 geom.timeRulerRect.Contains(mouse) || geom.overviewRect.Contains(mouse));

            const ZoomInputResult zr = InteractZoom(ctx, id, prevBounds, 1.0f, {
                .minZoom = 0.01f,
                .maxZoom = 100.0f,
                .defaultZoom = 1.0f,
                .step = 1.25f,
                .mode = ZoomStepMode::Exponential,
                .wheelRequiresPrimary = false,
                .hovered = timeWheelHover,
                .focused = ctx.IsFocused(id)
            });
            if (zr.activePinch) {
                st.dragMode = DragMode::None;
                st.activeMarkerIdx = -1;
            }
            if (zr.resetTriggered) {
                st.viewStartSec = 0.0;
                st.viewEndSec = totalDurationSec;
                st.viewMinFreqHz = absMinFreq;
                st.viewMaxFreqHz = nyquistHz;
                viewSpan = keel::max(1e-6, st.viewEndSec - st.viewStartSec);
                res.changed = true;
            } else if (zr.panChanged || zr.zoomChanged) {
                if (ZoomPanInterval1D(
                        st.viewStartSec,
                        st.viewEndSec,
                        0.0,
                        totalDurationSec,
                        minTimeSpan,
                        plotX,
                        plotW,
                        zr.focalPos.x,
                        zr.scaleRatio,
                        zr.panDelta.x)) {
                    viewSpan = keel::max(1e-6, st.viewEndSec - st.viewStartSec);
                    res.changed = true;
                }
            }
        }

        // 1. Secondary Mouse Wheel Zoom (Amplitude Gain, Frequency Band, or Colorbar Dynamic Range)
        const Vec2 remWheel = ctx.GetMouseWheel();
        if (baseRes.hovered && (keel::abs(remWheel.y) > 0.001f || keel::abs(remWheel.x) > 0.001f)) {
            const keel::f32 zoomStep = (remWheel.y > 0.0f) ? 0.80f : 1.25f;

            if (geom.waveRulerRect.Contains(mouse) || (geom.wavePlotRect.Contains(mouse) && mods.IsPrimary())) {
                // Vertical waveform gain zoom
                st.waveformGain = keel::clamp(st.waveformGain * (remWheel.y > 0.0f ? 1.25f : 0.80f), 0.1f, 64.0f);
                if (opts.waveformGainBinding) *opts.waveformGainBinding = st.waveformGain;
                res.changed = true;
                ctx.ConsumeMouseWheel();
            } else if (geom.specRulerRect.Contains(mouse) || (geom.specPlotRect.Contains(mouse) && mods.IsPrimary())) {
                // Vertical frequency band zoom anchored at cursor frequency
                const keel::f32 normY = 1.0f - keel::clamp((mouse.y - geom.specPlotRect.y) / keel::max(1.0f, geom.specPlotRect.h), 0.0f, 1.0f);
                const keel::f32 anchorFreq = NormalizedYToFreqHz(normY, st.viewMinFreqHz, st.viewMaxFreqHz, opts.frequencyScale);
                const keel::f32 curSpanF = st.viewMaxFreqHz - st.viewMinFreqHz;
                const keel::f32 newSpanF = keel::clamp(curSpanF * zoomStep, 100.0f, nyquistHz - absMinFreq);
                const keel::f32 ratio = (curSpanF > 1e-3f) ? ((anchorFreq - st.viewMinFreqHz) / curSpanF) : 0.5f;
                keel::f32 newF0 = anchorFreq - ratio * newSpanF;
                keel::f32 newF1 = newF0 + newSpanF;
                if (newF0 < absMinFreq) { newF0 = absMinFreq; newF1 = newF0 + newSpanF; }
                if (newF1 > nyquistHz)  { newF1 = nyquistHz;  newF0 = keel::max(absMinFreq, newF1 - newSpanF); }
                st.viewMinFreqHz = newF0;
                st.viewMaxFreqHz = newF1;
                res.changed = true;
                ctx.ConsumeMouseWheel();
            } else if (geom.colorbarRect.Contains(mouse)) {
                const keel::f32 curFloor = st.hasDbFloorOverride ? st.dbFloorOverride : opts.dbFloor;
                st.dbFloorOverride = keel::clamp(curFloor + (remWheel.y > 0.0f ? 4.0f : -4.0f), -130.0f, opts.dbCeil - 12.0f);
                st.hasDbFloorOverride = true;
                res.changed = true;
                ctx.ConsumeMouseWheel();
            }
        }

        // 2. Initiate Drag or Double-Click Actions on Mouse Press
        const Rect splitterHitRect = geom.splitterRect.Inset(-3.0f);
        if (baseRes.hovered && mouseClicked && prevBounds.Contains(mouse)) {
            const keel::f64 nowSec = ctx.GetCurrentTime();
            const bool isDoubleClick = (nowSec - st.lastClickTimeSec < 0.32) &&
                                       (keel::hypot(mouse.x - st.lastClickPos.x, mouse.y - st.lastClickPos.y) < 8.0f);
            st.lastClickTimeSec = nowSec;
            st.lastClickPos = mouse;

            st.dragStartMouse = mouse;
            st.dragStartView0 = st.viewStartSec;
            st.dragStartView1 = st.viewEndSec;
            st.dragStartSplit = st.splitRatio;
            st.dragStartGain = st.waveformGain;
            st.dragStartFreq0 = st.viewMinFreqHz;
            st.dragStartFreq1 = st.viewMaxFreqHz;
            st.dragStartDbFloor = st.hasDbFloorOverride ? st.dbFloorOverride : opts.dbFloor;
            st.dragStartSelection = st.selection;

            if (splitterHitRect.Contains(mouse)) {
                if (isDoubleClick) {
                    st.splitRatio = 0.5f;
                    if (opts.splitRatioBinding) *opts.splitRatioBinding = st.splitRatio;
                    res.changed = true;
                } else {
                    st.dragMode = DragMode::Splitter;
                }
            } else if (geom.overviewRect.Contains(mouse)) {
                const keel::f32 x0 = geom.overviewRect.x + keel::as<keel::f32>(st.viewStartSec / totalDurationSec) * geom.overviewRect.w;
                const keel::f32 x1 = geom.overviewRect.x + keel::as<keel::f32>(st.viewEndSec / totalDurationSec) * geom.overviewRect.w;
                const keel::f32 handleTol = 6.0f;
                if (keel::abs(mouse.x - x0) <= handleTol) {
                    st.dragMode = DragMode::OverviewResizeLeft;
                } else if (keel::abs(mouse.x - x1) <= handleTol) {
                    st.dragMode = DragMode::OverviewResizeRight;
                } else if (mouse.x >= x0 && mouse.x <= x1) {
                    st.dragMode = DragMode::OverviewPan;
                } else {
                    // Jump lens center to clicked overview position and pan
                    const keel::f64 clickT = keel::clamp(keel::as<keel::f64>((mouse.x - geom.overviewRect.x) / keel::max(1.0f, geom.overviewRect.w)), 0.0, 1.0) * totalDurationSec;
                    keel::f64 newT0 = clickT - 0.5 * viewSpan;
                    keel::f64 newT1 = newT0 + viewSpan;
                    if (newT0 < 0.0) { newT0 = 0.0; newT1 = viewSpan; }
                    if (newT1 > totalDurationSec) { newT1 = totalDurationSec; newT0 = keel::max(0.0, newT1 - viewSpan); }
                    st.viewStartSec = newT0;
                    st.viewEndSec = newT1;
                    st.dragStartView0 = newT0;
                    st.dragStartView1 = newT1;
                    st.dragMode = DragMode::OverviewPan;
                    res.changed = true;
                }
            } else if (geom.timeRulerRect.Contains(mouse)) {
                const keel::f64 clickTime = st.viewStartSec +
                    keel::clamp(keel::as<keel::f64>((mouse.x - geom.timeRulerRect.x) / keel::max(1.0f, geom.timeRulerRect.w)), 0.0, 1.0) * viewSpan;

                if (isDoubleClick && opts.allowMarkerEditing) {
                    if (hoveredMarker >= 0 && keel::as<keel::usize>(hoveredMarker) < markerList.size()) {
                        markerList.erase_at(keel::as<keel::usize>(hoveredMarker));
                    } else {
                        char lbl[32]{};
                        const keel::StringRef lblRef = keel::format_buf(lbl, "M%zu", markerList.size() + 1);
                        markerList.push_back(SignalMarker{clickTime, lblRef, Color(245, 158, 11, 255)});
                    }
                    res.changed = true;
                } else if (hoveredMarker >= 0 && opts.allowMarkerEditing) {
                    st.activeMarkerIdx = hoveredMarker;
                    st.dragMode = DragMode::MarkerMove;
                } else {
                    st.playheadSec = clickTime;
                    if (opts.playheadTimeSec) *opts.playheadTimeSec = st.playheadSec;
                    st.dragMode = DragMode::TimeRulerScrub;
                    res.changed = true;
                }
            } else if (geom.waveRulerRect.Contains(mouse)) {
                if (isDoubleClick) {
                    st.waveformGain = 1.0f;
                    if (opts.waveformGainBinding) *opts.waveformGainBinding = st.waveformGain;
                    res.changed = true;
                } else {
                    st.dragMode = DragMode::AmplitudeGain;
                }
            } else if (geom.specRulerRect.Contains(mouse)) {
                if (isDoubleClick) {
                    st.viewMinFreqHz = absMinFreq;
                    st.viewMaxFreqHz = nyquistHz;
                    res.changed = true;
                } else {
                    st.dragMode = DragMode::FrequencyPan;
                }
            } else if (geom.colorbarRect.Contains(mouse)) {
                if (isDoubleClick) {
                    st.hasDbFloorOverride = false;
                    res.changed = true;
                } else {
                    st.dragMode = DragMode::ColorbarFloor;
                }
            } else if (geom.wavePlotRect.Contains(mouse) || geom.specPlotRect.Contains(mouse)) {
                const bool inSpec = geom.specPlotRect.Contains(mouse);
                const Rect activePlot = inSpec ? geom.specPlotRect : geom.wavePlotRect;
                const keel::f64 clickTime = st.viewStartSec +
                    keel::clamp(keel::as<keel::f64>((mouse.x - activePlot.x) / keel::max(1.0f, activePlot.w)), 0.0, 1.0) * viewSpan;
                const keel::f32 normYBottom = inSpec
                    ? (1.0f - keel::clamp((mouse.y - activePlot.y) / keel::max(1.0f, activePlot.h), 0.0f, 1.0f))
                    : 0.5f;
                const keel::f32 clickFreq = inSpec
                    ? NormalizedYToFreqHz(normYBottom, st.viewMinFreqHz, st.viewMaxFreqHz, opts.frequencyScale)
                    : 0.0f;

                if (isDoubleClick) {
                    if (st.selection.active) {
                        st.selection = {};
                    } else {
                        st.viewStartSec = 0.0;
                        st.viewEndSec = totalDurationSec;
                        st.viewMinFreqHz = absMinFreq;
                        st.viewMaxFreqHz = nyquistHz;
                    }
                    if (opts.selection) *opts.selection = st.selection;
                    res.changed = true;
                } else if (mods.alt) {
                    st.dragMode = DragMode::PlotPan;
                } else {
                    // Check if grabbing selection edges or interior
                    const keel::f32 edgeTol = 6.0f;
                    bool grabbedHandle = false;
                    if (st.selection.active && st.selection.DurationSec() > 1e-6) {
                        const keel::f32 selX0 = activePlot.x + keel::as<keel::f32>((st.selection.MinTimeSec() - st.viewStartSec) / viewSpan) * activePlot.w;
                        const keel::f32 selX1 = activePlot.x + keel::as<keel::f32>((st.selection.MaxTimeSec() - st.viewStartSec) / viewSpan) * activePlot.w;

                        if (inSpec && st.selection.hasSpectralBox) {
                            const keel::f32 selYHigh = activePlot.Bottom() - FreqHzToNormalizedY(st.selection.MaxFreqHz(), st.viewMinFreqHz, st.viewMaxFreqHz, opts.frequencyScale) * activePlot.h;
                            const keel::f32 selYLow  = activePlot.Bottom() - FreqHzToNormalizedY(st.selection.MinFreqHz(), st.viewMinFreqHz, st.viewMaxFreqHz, opts.frequencyScale) * activePlot.h;
                            const bool inX = (mouse.x >= selX0 - edgeTol && mouse.x <= selX1 + edgeTol);
                            const bool inY = (mouse.y >= selYHigh - edgeTol && mouse.y <= selYLow + edgeTol);

                            if (inY && keel::abs(mouse.x - selX0) <= edgeTol) {
                                st.dragMode = DragMode::SelectResizeLeft;
                                grabbedHandle = true;
                            } else if (inY && keel::abs(mouse.x - selX1) <= edgeTol) {
                                st.dragMode = DragMode::SelectResizeRight;
                                grabbedHandle = true;
                            } else if (inX && keel::abs(mouse.y - selYHigh) <= edgeTol) {
                                st.dragMode = DragMode::SelectResizeHighFreq;
                                grabbedHandle = true;
                            } else if (inX && keel::abs(mouse.y - selYLow) <= edgeTol) {
                                st.dragMode = DragMode::SelectResizeLowFreq;
                                grabbedHandle = true;
                            } else if (mouse.x > selX0 && mouse.x < selX1 && mouse.y > selYHigh && mouse.y < selYLow) {
                                st.dragMode = DragMode::SelectMoveBox;
                                grabbedHandle = true;
                            }
                        } else {
                            if (keel::abs(mouse.x - selX0) <= edgeTol) {
                                st.dragMode = DragMode::SelectResizeLeft;
                                grabbedHandle = true;
                            } else if (keel::abs(mouse.x - selX1) <= edgeTol) {
                                st.dragMode = DragMode::SelectResizeRight;
                                grabbedHandle = true;
                            }
                        }
                    }

                    if (!grabbedHandle) {
                        st.playheadSec = clickTime;
                        if (opts.playheadTimeSec) *opts.playheadTimeSec = st.playheadSec;
                        st.dragAnchorTimeSec = clickTime;
                        st.dragAnchorFreqHz = clickFreq;
                        st.dragMode = (inSpec && opts.allowSpectralSelection) ? DragMode::SpecSelectNew : DragMode::WaveSelectNew;
                        res.changed = true;
                    }
                }
            }
        }

        // Middle or Right mouse button drag on plot -> Pan
        if (st.dragMode == DragMode::None && (middleDown || rightDown) &&
            (geom.wavePlotRect.Contains(mouse) || geom.specPlotRect.Contains(mouse))) {
            st.dragStartMouse = mouse;
            st.dragStartView0 = st.viewStartSec;
            st.dragStartView1 = st.viewEndSec;
            st.dragStartFreq0 = st.viewMinFreqHz;
            st.dragStartFreq1 = st.viewMaxFreqHz;
            st.dragMode = DragMode::PlotPan;
        }

        // 3. Process Active Drag
        if (st.dragMode != DragMode::None) {
            const bool keepDragging = (st.dragMode == DragMode::PlotPan)
                ? (mouseDown || middleDown || rightDown)
                : mouseDown;

            if (!keepDragging) {
                st.dragMode = DragMode::None;
                st.activeMarkerIdx = -1;
            } else {
                ctx.ClaimTouchDrag();
                const keel::f32 dx = mouse.x - st.dragStartMouse.x;
                const keel::f32 dy = mouse.y - st.dragStartMouse.y;
                const keel::f32 plotW = keel::max(1.0f, geom.wavePlotRect.w > 0.0f ? geom.wavePlotRect.w : geom.specPlotRect.w);
                const keel::f64 startSpan = keel::max(1e-6, st.dragStartView1 - st.dragStartView0);

                switch (st.dragMode) {
                    case DragMode::Splitter: {
                        const keel::f32 bodyTop = geom.topPanelRect.y;
                        const keel::f32 bodyH = keel::max(1.0f, geom.bottomPanelRect.Bottom() - bodyTop - geom.splitterRect.h);
                        st.splitRatio = keel::clamp((mouse.y - bodyTop) / bodyH, 0.0f, 1.0f);
                        if (opts.splitRatioBinding) *opts.splitRatioBinding = st.splitRatio;
                        res.changed = true;
                        break;
                    }
                    case DragMode::OverviewPan: {
                        const keel::f64 dt = keel::as<keel::f64>(dx / keel::max(1.0f, geom.overviewRect.w)) * totalDurationSec;
                        keel::f64 t0 = st.dragStartView0 + dt;
                        keel::f64 t1 = st.dragStartView1 + dt;
                        if (t0 < 0.0) { t0 = 0.0; t1 = startSpan; }
                        if (t1 > totalDurationSec) { t1 = totalDurationSec; t0 = keel::max(0.0, t1 - startSpan); }
                        st.viewStartSec = t0;
                        st.viewEndSec = t1;
                        res.changed = true;
                        break;
                    }
                    case DragMode::OverviewResizeLeft: {
                        const keel::f64 dt = keel::as<keel::f64>(dx / keel::max(1.0f, geom.overviewRect.w)) * totalDurationSec;
                        st.viewStartSec = keel::clamp(st.dragStartView0 + dt, 0.0, st.viewEndSec - minTimeSpan);
                        res.changed = true;
                        break;
                    }
                    case DragMode::OverviewResizeRight: {
                        const keel::f64 dt = keel::as<keel::f64>(dx / keel::max(1.0f, geom.overviewRect.w)) * totalDurationSec;
                        st.viewEndSec = keel::clamp(st.dragStartView1 + dt, st.viewStartSec + minTimeSpan, totalDurationSec);
                        res.changed = true;
                        break;
                    }
                    case DragMode::TimeRulerScrub: {
                        const keel::f64 rel = keel::clamp(keel::as<keel::f64>((mouse.x - geom.timeRulerRect.x) / keel::max(1.0f, geom.timeRulerRect.w)), 0.0, 1.0);
                        st.playheadSec = st.viewStartSec + rel * viewSpan;
                        if (opts.playheadTimeSec) *opts.playheadTimeSec = st.playheadSec;
                        res.changed = true;
                        break;
                    }
                    case DragMode::MarkerMove: {
                        if (st.activeMarkerIdx >= 0 && keel::as<keel::usize>(st.activeMarkerIdx) < markerList.size()) {
                            const keel::f64 rel = keel::clamp(keel::as<keel::f64>((mouse.x - geom.timeRulerRect.x) / keel::max(1.0f, geom.timeRulerRect.w)), 0.0, 1.0);
                            markerList[keel::as<keel::usize>(st.activeMarkerIdx)].timeSec =
                                keel::clamp(st.viewStartSec + rel * viewSpan, 0.0, totalDurationSec);
                            res.activeMarkerIndex = st.activeMarkerIdx;
                            res.changed = true;
                        }
                        break;
                    }
                    case DragMode::AmplitudeGain: {
                        const keel::f32 factor = keel::pow(2.0f, -dy / 45.0f);
                        st.waveformGain = keel::clamp(st.dragStartGain * factor, 0.1f, 64.0f);
                        if (opts.waveformGainBinding) *opts.waveformGainBinding = st.waveformGain;
                        res.changed = true;
                        break;
                    }
                    case DragMode::FrequencyPan: {
                        const keel::f32 fSpan = st.dragStartFreq1 - st.dragStartFreq0;
                        const keel::f32 df = (dy / keel::max(1.0f, geom.specRulerRect.h)) * fSpan;
                        keel::f32 f0 = st.dragStartFreq0 + df;
                        keel::f32 f1 = st.dragStartFreq1 + df;
                        if (f0 < absMinFreq) { f0 = absMinFreq; f1 = f0 + fSpan; }
                        if (f1 > nyquistHz)  { f1 = nyquistHz;  f0 = keel::max(absMinFreq, f1 - fSpan); }
                        st.viewMinFreqHz = f0;
                        st.viewMaxFreqHz = f1;
                        res.changed = true;
                        break;
                    }
                    case DragMode::ColorbarFloor: {
                        st.dbFloorOverride = keel::clamp(st.dragStartDbFloor + dy * 0.4f, -130.0f, opts.dbCeil - 12.0f);
                        st.hasDbFloorOverride = true;
                        res.changed = true;
                        break;
                    }
                    case DragMode::PlotPan: {
                        const keel::f64 dt = -keel::as<keel::f64>(dx / plotW) * startSpan;
                        keel::f64 t0 = st.dragStartView0 + dt;
                        keel::f64 t1 = st.dragStartView1 + dt;
                        if (t0 < 0.0) { t0 = 0.0; t1 = startSpan; }
                        if (t1 > totalDurationSec) { t1 = totalDurationSec; t0 = keel::max(0.0, t1 - startSpan); }
                        st.viewStartSec = t0;
                        st.viewEndSec = t1;

                        if (geom.specPlotRect.h > 0.0f && st.dragStartMouse.y >= geom.specPlotRect.y && st.dragStartMouse.y <= geom.specPlotRect.Bottom()) {
                            const keel::f32 fSpan = st.dragStartFreq1 - st.dragStartFreq0;
                            const keel::f32 df = (dy / keel::max(1.0f, geom.specPlotRect.h)) * fSpan;
                            keel::f32 f0 = st.dragStartFreq0 + df;
                            keel::f32 f1 = st.dragStartFreq1 + df;
                            if (f0 < absMinFreq) { f0 = absMinFreq; f1 = f0 + fSpan; }
                            if (f1 > nyquistHz)  { f1 = nyquistHz;  f0 = keel::max(absMinFreq, f1 - fSpan); }
                            st.viewMinFreqHz = f0;
                            st.viewMaxFreqHz = f1;
                        }
                        res.changed = true;
                        break;
                    }
                    case DragMode::WaveSelectNew: {
                        if (keel::abs(dx) > 3.0f) {
                            const keel::f64 curT = st.viewStartSec +
                                keel::clamp(keel::as<keel::f64>((mouse.x - geom.wavePlotRect.x) / plotW), 0.0, 1.0) * viewSpan;
                            st.selection.active = true;
                            st.selection.startTimeSec = keel::min(st.dragAnchorTimeSec, curT);
                            st.selection.endTimeSec = keel::max(st.dragAnchorTimeSec, curT);
                            st.selection.hasSpectralBox = false;
                            if (opts.selection) *opts.selection = st.selection;
                            res.changed = true;
                        }
                        break;
                    }
                    case DragMode::SpecSelectNew: {
                        if (keel::hypot(dx, dy) > 3.0f) {
                            const keel::f64 curT = st.viewStartSec +
                                keel::clamp(keel::as<keel::f64>((mouse.x - geom.specPlotRect.x) / plotW), 0.0, 1.0) * viewSpan;
                            const keel::f32 normYBottom = 1.0f - keel::clamp((mouse.y - geom.specPlotRect.y) / keel::max(1.0f, geom.specPlotRect.h), 0.0f, 1.0f);
                            const keel::f32 curF = NormalizedYToFreqHz(normYBottom, st.viewMinFreqHz, st.viewMaxFreqHz, opts.frequencyScale);
                            st.selection.active = true;
                            st.selection.startTimeSec = keel::min(st.dragAnchorTimeSec, curT);
                            st.selection.endTimeSec = keel::max(st.dragAnchorTimeSec, curT);
                            st.selection.hasSpectralBox = true;
                            st.selection.lowFreqHz = keel::min(st.dragAnchorFreqHz, curF);
                            st.selection.highFreqHz = keel::max(st.dragAnchorFreqHz, curF);
                            if (opts.selection) *opts.selection = st.selection;
                            res.changed = true;
                        }
                        break;
                    }
                    case DragMode::SelectResizeLeft: {
                        const keel::f64 curT = st.viewStartSec +
                            keel::clamp(keel::as<keel::f64>((mouse.x - (geom.wavePlotRect.w > 0.0f ? geom.wavePlotRect.x : geom.specPlotRect.x)) / plotW), 0.0, 1.0) * viewSpan;
                        st.selection.startTimeSec = keel::min(curT, st.dragStartSelection.MaxTimeSec() - 1e-5);
                        st.selection.endTimeSec = st.dragStartSelection.MaxTimeSec();
                        if (opts.selection) *opts.selection = st.selection;
                        res.changed = true;
                        break;
                    }
                    case DragMode::SelectResizeRight: {
                        const keel::f64 curT = st.viewStartSec +
                            keel::clamp(keel::as<keel::f64>((mouse.x - (geom.wavePlotRect.w > 0.0f ? geom.wavePlotRect.x : geom.specPlotRect.x)) / plotW), 0.0, 1.0) * viewSpan;
                        st.selection.startTimeSec = st.dragStartSelection.MinTimeSec();
                        st.selection.endTimeSec = keel::max(curT, st.dragStartSelection.MinTimeSec() + 1e-5);
                        if (opts.selection) *opts.selection = st.selection;
                        res.changed = true;
                        break;
                    }
                    case DragMode::SelectResizeHighFreq: {
                        const keel::f32 normYBottom = 1.0f - keel::clamp((mouse.y - geom.specPlotRect.y) / keel::max(1.0f, geom.specPlotRect.h), 0.0f, 1.0f);
                        const keel::f32 curF = NormalizedYToFreqHz(normYBottom, st.viewMinFreqHz, st.viewMaxFreqHz, opts.frequencyScale);
                        st.selection.lowFreqHz = st.dragStartSelection.MinFreqHz();
                        st.selection.highFreqHz = keel::max(curF, st.dragStartSelection.MinFreqHz() + 10.0f);
                        if (opts.selection) *opts.selection = st.selection;
                        res.changed = true;
                        break;
                    }
                    case DragMode::SelectResizeLowFreq: {
                        const keel::f32 normYBottom = 1.0f - keel::clamp((mouse.y - geom.specPlotRect.y) / keel::max(1.0f, geom.specPlotRect.h), 0.0f, 1.0f);
                        const keel::f32 curF = NormalizedYToFreqHz(normYBottom, st.viewMinFreqHz, st.viewMaxFreqHz, opts.frequencyScale);
                        st.selection.lowFreqHz = keel::min(curF, st.dragStartSelection.MaxFreqHz() - 10.0f);
                        st.selection.highFreqHz = st.dragStartSelection.MaxFreqHz();
                        if (opts.selection) *opts.selection = st.selection;
                        res.changed = true;
                        break;
                    }
                    case DragMode::SelectMoveBox: {
                        const keel::f64 dt = keel::as<keel::f64>(dx / plotW) * viewSpan;
                        const keel::f64 selDur = st.dragStartSelection.DurationSec();
                        const keel::f64 newT0 = keel::clamp(st.dragStartSelection.MinTimeSec() + dt, 0.0, keel::max(0.0, totalDurationSec - selDur));
                        st.selection.startTimeSec = newT0;
                        st.selection.endTimeSec = newT0 + selDur;

                        if (st.dragStartSelection.hasSpectralBox && geom.specPlotRect.h > 0.0f) {
                            const keel::f32 df = -(dy / keel::max(1.0f, geom.specPlotRect.h)) * (st.viewMaxFreqHz - st.viewMinFreqHz);
                            const keel::f32 bw = st.dragStartSelection.BandwidthHz();
                            const keel::f32 newF0 = keel::clamp(st.dragStartSelection.MinFreqHz() + df, absMinFreq, keel::max(absMinFreq, nyquistHz - bw));
                            st.selection.lowFreqHz = newF0;
                            st.selection.highFreqHz = newF0 + bw;
                        }
                        if (opts.selection) *opts.selection = st.selection;
                        res.changed = true;
                        break;
                    }
                    default:
                        break;
                }
            }
        }
    }

    // Write back two-way camera bindings whenever interactive camera changed
    if (res.changed || opts.requestResetView || opts.requestViewStartSec.has_value() ||
        opts.requestViewEndSec.has_value() || opts.requestFreqRangeHz.has_value()) {
        opts.viewStartSecBinding.set(st.viewStartSec);
        opts.viewEndSecBinding.set(st.viewEndSec);
        opts.viewMinFreqHzBinding.set(st.viewMinFreqHz);
        opts.viewMaxFreqHzBinding.set(st.viewMaxFreqHz);
    }

    // Ensure spectrogram cache is updated for current view parameters
    const keel::f32 effectiveDbFloor = st.hasDbFloorOverride ? st.dbFloorOverride : opts.dbFloor;
    const bool gpuShadersActive = (canvas && canvas->SupportsGpuShaders());
    if (opts.displayMode != SignalDisplayMode::WaveformOnly) {
        st.specCache.EnsureValid(
            samples,
            winOffsetFrames,
            fp,
            sampleRate,
            st.viewStartSec,
            st.viewEndSec,
            st.viewMinFreqHz,
            st.viewMaxFreqHz,
            opts.fftSize,
            opts.fftWindow,
            opts.frequencyScale,
            opts.colormap,
            effectiveDbFloor,
            opts.dbCeil,
            gpuShadersActive
        );
    }

    // Populate live response telemetry
    res.viewStartSec = st.viewStartSec;
    res.viewEndSec = st.viewEndSec;
    res.totalDurationSec = totalDurationSec;
    res.totalSamples = keel::as<keel::usize>(totalFrames);
    res.splitRatio = st.splitRatio;
    res.waveformGain = st.waveformGain;
    res.viewMinFreqHz = st.viewMinFreqHz;
    res.viewMaxFreqHz = st.viewMaxFreqHz;
    res.playheadSec = st.playheadSec;
    res.selection = st.selection;

    if (st.selection.active && totalFrames > 0u) {
        const keel::u64 g0 = keel::as<keel::u64>(keel::clamp(st.selection.MinTimeSec() * sampleRate, 0.0, keel::as<keel::f64>(totalFrames - 1u)));
        const keel::u64 g1 = keel::as<keel::u64>(keel::clamp(st.selection.MaxTimeSec() * sampleRate, keel::as<keel::f64>(g0 + 1u), keel::as<keel::f64>(totalFrames)));
        const PeakBucket pb = st.pyramid.QueryGlobalRange(samples, winOffsetFrames, totalFrames, g0, g1);
        const keel::f32 peakAbs = keel::max(keel::abs(pb.minVal), keel::abs(pb.maxVal));
        res.selectionPeakDbFs = 20.0f * keel::log10(keel::max(1e-6f, peakAbs));
        res.selectionRmsDbFs = 20.0f * keel::log10(keel::max(1e-6f, pb.rmsVal));
        res.selectionCentroidHz = st.selection.hasSpectralBox
            ? 0.5f * (st.selection.MinFreqHz() + st.selection.MaxFreqHz())
            : 0.5f * (st.viewMinFreqHz + st.viewMaxFreqHz);
    }

    const bool inWave = geom.wavePlotRect.w > 0.0f && geom.wavePlotRect.h > 0.0f && geom.wavePlotRect.Contains(mouse);
    const bool inSpec = geom.specPlotRect.w > 0.0f && geom.specPlotRect.h > 0.0f && geom.specPlotRect.Contains(mouse);
    res.cursorInsidePlot = (inWave || inSpec) && baseRes.hovered;
    if (res.cursorInsidePlot) {
        const Rect activePlot = inSpec ? geom.specPlotRect : geom.wavePlotRect;
        const keel::f32 normX = keel::clamp((mouse.x - activePlot.x) / keel::max(1.0f, activePlot.w), 0.0f, 1.0f);
        res.cursorTimeSec = st.viewStartSec + keel::as<keel::f64>(normX) * (st.viewEndSec - st.viewStartSec);
        if (totalFrames > 0u) {
            const keel::u64 gIdx = keel::min(
                totalFrames - 1u,
                keel::round_u64(res.cursorTimeSec * keel::as<keel::f64>(sampleRate))
            );
            res.cursorSampleIndex = keel::as<keel::usize>(gIdx);
            if (!samples.empty() && gIdx >= winOffsetFrames && (gIdx - winOffsetFrames) < samples.size()) {
                res.cursorAmplitude = samples[keel::as<keel::usize>(gIdx - winOffsetFrames)];
            } else {
                res.cursorAmplitude = 0.0f;
            }
            res.cursorDbFs = 20.0f * keel::log10(keel::max(1e-6f, keel::abs(res.cursorAmplitude)));
        }
        if (inSpec) {
            const keel::f32 normYFromTop = keel::clamp((mouse.y - geom.specPlotRect.y) / keel::max(1.0f, geom.specPlotRect.h), 0.0f, 1.0f);
            res.cursorFreqHz = NormalizedYToFreqHz(1.0f - normYFromTop, st.viewMinFreqHz, st.viewMaxFreqHz, opts.frequencyScale);
            res.cursorSpectralDb = st.specCache.SampleDbAt(normX, normYFromTop);
        } else {
            res.cursorFreqHz = 0.0f;
            res.cursorSpectralDb = st.specCache.SampleDbAt(normX, 0.5f);
        }
    }

    if (baseRes.hovered && !opts.tooltip.empty()) {
        ctx.SetTooltip(opts.tooltip, baseRes.rect);
    }

    // Create Scene Graph Node
    Node* node = ctx.CreateNode(keel::from_underlying<NodeType>(keel::as<keel::u16>(NodeType::User) + 1u), id);
    auto* payload = ctx.AllocPayload<SignalViewPayload>();
    payload->samples = samples;
    payload->opts = opts;
    payload->opts.tooltip = ctx.AllocText(opts.tooltip);
    payload->opts.channelLabel = ctx.AllocText(opts.channelLabel);
    payload->state = &st;
    payload->mousePos = mouse;
    payload->isHovered = baseRes.hovered;

    node->text = "SignalView";
    node->SetPayload(payload);

    keel::u64 markerFp = keel::hash_args(markerList.size());
    for (const auto& mk : markerList) {
        keel::hash_append(markerFp, mk.timeSec, mk.label);
    }

    const bool splitterHovered = (st.dragMode == DragMode::Splitter) ||
        (baseRes.hovered && geom.splitterRect.w > 0.0f && geom.splitterRect.h > 0.0f &&
         geom.splitterRect.Inset(-2.0f).Contains(mouse));
    const bool trackCrosshairPos = opts.showCrosshair && res.cursorInsidePlot;

    node->visualHash = keel::hash_args(
        fp,
        keel::as<keel::u8>(opts.displayMode),
        keel::as<keel::u8>(opts.panelOrder),
        payload->opts.channelLabel.text,
        keel::as<keel::u8>(opts.amplitudeScale),
        keel::as<keel::u8>(opts.frequencyScale),
        keel::as<keel::u8>(opts.colormap),
        keel::as<keel::u8>(opts.fftWindow),
        opts.fftSize,
        effectiveDbFloor,
        opts.dbCeil,
        opts.showOverviewBar,
        opts.showTimeRuler,
        opts.showAmplitudeRuler,
        opts.showFrequencyRuler,
        opts.showColorbar,
        opts.showGrid,
        opts.showRms,
        opts.showCrosshair,
        st.viewStartSec,
        st.viewEndSec,
        st.splitRatio,
        st.waveformGain,
        st.viewMinFreqHz,
        st.viewMaxFreqHz,
        st.playheadSec,
        st.selection.active,
        st.selection.startTimeSec,
        st.selection.endTimeSec,
        st.selection.hasSpectralBox,
        st.selection.lowFreqHz,
        st.selection.highFreqHz,
        markerFp,
        splitterHovered,
        trackCrosshairPos ? mouse.x : -1.0f,
        trackCrosshairPos ? mouse.y : -1.0f,
        keel::as<keel::u8>(st.dragMode),
        activeSize,
        effectiveDisabled,
        gpuShadersActive,
        opts.background,
        opts.border
    );

    node->measureFn = [](const Node* n, keel::f32 availableWidth, ICanvas* c, const UiTheme& th) noexcept -> Vec2 {
        const auto* p = n->As<SignalViewPayload>();
        if (!p) return {0.0f, 0.0f};
        SignalViewOptions effOpts = p->opts;
        if (n->widthMode == SizeMode::Stretch && !effOpts.width.IsFixed()) {
            effOpts.width = SizeMode::Stretch;
        }
        return SignalView::Measure(p->samples, effOpts, n->uiSize, c, th, availableWidth);
    };

    node->renderFn = [](const Node* n, ICanvas& c, const UiTheme& th) noexcept {
        const auto* p = n->As<SignalViewPayload>();
        if (!p || !p->state) return;

        const SignalViewOptions& o = p->opts;
        SignalViewInternalState& s = *p->state;
        constexpr keel::f32 scale = 1.0f;

        const Rect box = n->computedRect;
        if (box.w <= 4.0f || box.h <= 4.0f) return;

        const keel::f32 rad = o.border.radius.has_value() ? *o.border.radius : th.GetRadius(n->uiSize);
        const bool isDark = (th.mode == ThemeMode::Dark);
        const Color defaultBgSurface = isDark ? Color(11, 15, 25, 255) : Color(248, 250, 252, 255);
        const Color bgSurface = th.ResolveColor(o.background, n->hovered, n->pressed, n->disabled, defaultBgSurface);
        const Color rulerBg   = isDark ? Color(17, 24, 39, 255) : Color(238, 242, 247, 255);
        const Color gridCol   = isDark ? Color(51, 65, 85, 95)  : Color(203, 213, 225, 140);
        const Color subGridCol = isDark ? Color(30, 41, 59, 90) : Color(226, 232, 240, 120);
        const Color borderCol = th.ResolveColor(o.border.color, n->hovered, n->pressed, n->disabled, th.palette.borderSubtle);
        const keel::f32 borderW   = (o.border.width > 0.0f) ? o.border.width : 1.0f;
        const Color textMuted = th.palette.textMuted;
        const Color textSec   = th.palette.textSecondary;

        const SignalViewGeometry g = ComputeSignalGeometry(box, o, s.splitRatio);
        const keel::f32 sampleRate = keel::max(1.0f, o.sampleRate);
        const keel::u64 totalFrames = (o.totalSignalFrames > 0u)
            ? o.totalSignalFrames
            : keel::as<keel::u64>(p->samples.size());
        const keel::u64 winOffsetFrames = o.sampleWindowOffsetFrames;
        const keel::f64 totalDur = (totalFrames > 0u)
            ? (keel::as<keel::f64>(totalFrames) / keel::as<keel::f64>(sampleRate))
            : 1.0;
        const keel::f64 viewSpan = keel::max(1e-6, s.viewEndSec - s.viewStartSec);
        const keel::f32 smallFs = th.GetFontSize(TextRole::LabelSmall);
        const keel::ArrayRef<SignalMarker> markers = o.markers ? o.markers.as_ref() : s.markers.as_ref();
        const keel::f32 effFloor = s.hasDbFloorOverride ? s.dbFloorOverride : o.dbFloor;

        keel::u64 markerFp = keel::hash_args(markers.size());
        for (const auto& mk : markers) {
            keel::hash_append(markerFp, mk.timeSec, mk.label, mk.color);
        }

        const keel::u64 staticKey = keel::hash_args(
            s.lastSignalFp,
            keel::round(box.x * 2.0f),
            keel::round(box.y * 2.0f),
            keel::round(box.w * 2.0f),
            keel::round(box.h * 2.0f),
            scale,
            c.GetScale(),
            isDark,
            th.palette.accent.ToUint32(),
            c.SupportsGpuShaders(),
            keel::as<keel::u8>(o.displayMode),
            keel::as<keel::u8>(o.panelOrder),
            keel::as<keel::u8>(o.amplitudeScale),
            keel::as<keel::u8>(o.frequencyScale),
            keel::as<keel::u8>(o.colormap),
            keel::as<keel::u8>(o.fftWindow),
            o.fftSize,
            effFloor,
            o.dbCeil,
            o.showOverviewBar,
            o.showTimeRuler,
            o.showAmplitudeRuler,
            o.showFrequencyRuler,
            o.showColorbar,
            o.showGrid,
            o.showRms,
            s.viewStartSec,
            s.viewEndSec,
            s.splitRatio,
            s.waveformGain,
            s.viewMinFreqHz,
            s.viewMaxFreqHz,
            markerFp,
            bgSurface.ToUint32(),
            borderCol.ToUint32(),
            borderW,
            rad
        );

        static constexpr keel::StringRef kSpectrogramFragGlsl = R"(
#ifdef GL_ES
precision highp float;
#endif
varying vec2 v_uv;

uniform vec2 u_GridDims; // x=texWidth, y=texHeight
uniform vec3 u_BgColor;
uniform vec4 u_Params[8];
// u_Params[0]: x=dbFloor, y=dbCeil
uniform sampler2D u_DataTex;
uniform sampler2D u_LutTex;

float decodeRG16(vec4 texel) {
    return (texel.r * 65280.0 + texel.g * 255.0) / 65535.0;
}

float sampleDbTexel(float xIdx, float yIdx) {
    vec2 uv = vec2((xIdx + 0.5) / u_GridDims.x, (yIdx + 0.5) / u_GridDims.y);
    return -140.0 + decodeRG16(texture2D(u_DataTex, uv)) * 160.0;
}

void main() {
    float xFloat = clamp(v_uv.x * u_GridDims.x - 0.5, 0.0, max(0.0, u_GridDims.x - 1.0));
    float yFloat = clamp(v_uv.y * u_GridDims.y - 0.5, 0.0, max(0.0, u_GridDims.y - 1.0));

    float x0 = floor(xFloat);
    float x1 = min(u_GridDims.x - 1.0, x0 + 1.0);
    float fx = xFloat - x0;

    float y0 = floor(yFloat);
    float y1 = min(u_GridDims.y - 1.0, y0 + 1.0);
    float fy = yFloat - y0;

    float v00 = sampleDbTexel(x0, y0);
    float v10 = sampleDbTexel(x1, y0);
    float v01 = sampleDbTexel(x0, y1);
    float v11 = sampleDbTexel(x1, y1);

    float v0 = v00 + fx * (v10 - v00);
    float v1 = v01 + fx * (v11 - v01);
    float dbVal = v0 + fy * (v1 - v0);

    float dbFloor = u_Params[0].x;
    float dbCeil = u_Params[0].y;
    float norm = clamp((dbVal - dbFloor) / max(1.0, dbCeil - dbFloor), 0.0, 1.0);

    vec4 mapped = texture2D(u_LutTex, vec2((norm * 255.0 + 0.5) / 256.0, 0.5));
    gl_FragColor = vec4(mapped.rgb, 1.0);
}
)";

        auto makeSpecGpuDesc = [&]() {
            ICanvas::GpuShaderPassDesc gpuDesc{};
            gpuDesc.widgetId = n->id.value;
            gpuDesc.shader = {
                .shaderId = "guikit.spectrogram.v1",
                .glslEs2 = kSpectrogramFragGlsl
            };
            gpuDesc.plotRect = g.specPlotRect;
            gpuDesc.bgColor = Color(8, 6, 22, 255);
            gpuDesc.dataField = {s.specCache.dbGrid, SpectrogramCache::kTexH, SpectrogramCache::kTexW};
            gpuDesc.fullGeneration = s.specCache.dbGridGeneration;
            gpuDesc.dataNormOffset = -140.0f;
            gpuDesc.dataNormScale = 160.0f;
            gpuDesc.colormapId = keel::as<keel::u8>(o.colormap);
            gpuDesc.lutAbgr256 = GetColormapLutAbgr(o.colormap);
            gpuDesc.params[0] = {s.specCache.dbFloor, s.specCache.dbCeil, 0.0f, 0.0f};
            return gpuDesc;
        };

        auto drawStaticOverlay = [&](ICanvas& sink, Rect localBox, bool includeSpecShader) {
            const SignalViewGeometry lg = ComputeSignalGeometry(localBox, o, s.splitRatio);
            const bool isGpuSink = !sink.UsesCpuFramebuffer();

            // 1. Overview Minimap Bar (Static part)
            if (o.showOverviewBar && lg.overviewRect.w > 0.0f && lg.overviewRect.h > 0.0f) {
                sink.DrawRect(Rect(localBox.x, lg.overviewRect.y, localBox.w, lg.overviewRect.h), rulerBg);
                sink.DrawTextBox("OVERVIEW", Rect(localBox.x + 6.0f * scale, lg.overviewRect.y, keel::max(0.0f, lg.overviewRect.x - localBox.x - 8.0f * scale), lg.overviewRect.h),
                                 smallFs * 0.85f, textMuted, 0.0f, 0.5f);

                const Rect ov = lg.overviewRect;
                const Color ovBgCol = isDark ? Color(8, 12, 20, 255) : Color(230, 236, 244, 255);
                if (isGpuSink) {
                    sink.DrawRect(ov, ovBgCol);
                    if (!s.pyramid.overview256.empty()) {
                        const Color barCol = BlendColorOverOpaque(ovBgCol, th.palette.accent.WithAlpha(165));
                        const keel::usize bins = s.pyramid.overview256.size();
                        const keel::u32 numCols = keel::clamp(keel::round_u32(ov.w), 1u, keel::as<keel::u32>(bins));
                        const keel::f32 colW = ov.w / keel::as<keel::f32>(numCols);
                        const keel::f32 midY = ov.y + ov.h * 0.5f;
                        const keel::f32 halfH = ov.h * 0.44f;
                        for (keel::u32 x = 0; x < numCols; ++x) {
                            const keel::usize binIdx = keel::min(bins - 1u, (keel::as<keel::usize>(x) * bins) / numCols);
                            const auto& pk = s.pyramid.overview256[binIdx];
                            const keel::f32 y0 = midY - keel::clamp(pk.maxVal, -1.0f, 1.0f) * halfH;
                            const keel::f32 y1 = keel::max(y0 + 1.0f, midY - keel::clamp(pk.minVal, -1.0f, 1.0f) * halfH);
                            sink.DrawRect(Rect(ov.x + keel::as<keel::f32>(x) * colW, y0, keel::max(1.0f, colW), y1 - y0), barCol);
                        }
                    }
                } else {
                    const keel::u32 ovW = keel::max(1u, keel::round_u32(ov.w));
                    const keel::u32 ovH = keel::max(1u, keel::round_u32(ov.h));
                    s.overviewCache.EnsureValid(s.pyramid, s.lastSignalFp, ovW, ovH, isDark, th.palette.accent);
                    if (!s.overviewCache.pixels.empty()) {
                        sink.DrawPixels({s.overviewCache.pixels, s.overviewCache.width, s.overviewCache.height}, ov);
                    } else {
                        sink.DrawRect(ov, ovBgCol);
                    }
                }

                // Viewport lens [viewStartSec .. viewEndSec]
                const keel::f32 lx0 = ov.x + keel::as<keel::f32>(s.viewStartSec / totalDur) * ov.w;
                const keel::f32 lx1 = ov.x + keel::as<keel::f32>(s.viewEndSec / totalDur) * ov.w;
                const Rect lensRect(lx0, ov.y + 1.0f, keel::max(4.0f, lx1 - lx0), ov.h - 2.0f);
                sink.DrawRoundRect(lensRect, 3.0f * scale,
                                   th.palette.accent.WithAlpha(38),
                                   th.palette.accent,
                                   1.5f);
                sink.DrawRect(Rect(lensRect.x, lensRect.y + 3.0f * scale, 2.5f * scale, keel::max(2.0f, lensRect.h - 6.0f * scale)), th.palette.accent);
                sink.DrawRect(Rect(lensRect.Right() - 2.5f * scale, lensRect.y + 3.0f * scale, 2.5f * scale, keel::max(2.0f, lensRect.h - 6.0f * scale)), th.palette.accent);
                sink.DrawLine({localBox.x, ov.Bottom()}, {localBox.Right(), ov.Bottom()}, borderCol, 1.0f);
            }

            // 2. Compute Shared Adaptive Time Grid Ticks
            const keel::f32 maxTimeTicks = keel::max(3.0f, keel::floor(lg.timeRulerRect.w / (88.0f * scale)));
            const keel::f64 majorTimeStep = NiceTimeStep(viewSpan, maxTimeTicks);
            const keel::f64 minorTimeStep = majorTimeStep * 0.2;
            const keel::f64 firstMajorTime = keel::ceil(s.viewStartSec / majorTimeStep) * majorTimeStep;
            const keel::f64 firstMinorTime = keel::ceil(s.viewStartSec / minorTimeStep) * minorTimeStep;

            // 3. Time Ruler & Cue Markers
            if (o.showTimeRuler && lg.timeRulerRect.w > 0.0f && lg.timeRulerRect.h > 0.0f) {
                const Rect tr = lg.timeRulerRect;
                sink.DrawRect(Rect(localBox.x, tr.y, localBox.w, tr.h), rulerBg);
                sink.DrawTextBox(o.amplitudeScale == AmplitudeScale::dBFS ? "dBFS / Hz" : "LIN / Hz",
                                 Rect(localBox.x + 6.0f * scale, tr.y, keel::max(0.0f, tr.x - localBox.x - 8.0f * scale), tr.h),
                                 smallFs * 0.85f, textMuted, 0.0f, 0.5f);

                for (keel::f64 t = firstMinorTime; t <= s.viewEndSec + 1e-9; t += minorTimeStep) {
                    const keel::f32 tx = tr.x + keel::as<keel::f32>((t - s.viewStartSec) / viewSpan) * tr.w;
                    if (tx >= tr.x && tx <= tr.Right()) {
                        sink.DrawLine({tx, tr.Bottom() - 4.0f * scale}, {tx, tr.Bottom()}, borderCol, 1.0f);
                    }
                }

                for (keel::f64 t = firstMajorTime; t <= s.viewEndSec + 1e-9; t += majorTimeStep) {
                    const keel::f32 tx = tr.x + keel::as<keel::f32>((t - s.viewStartSec) / viewSpan) * tr.w;
                    if (tx >= tr.x && tx <= tr.Right()) {
                        sink.DrawLine({tx, tr.Bottom() - 8.0f * scale}, {tx, tr.Bottom()}, textMuted, 1.0f);
                        const auto lbl = FormatTimeTick(t, viewSpan);
                        sink.DrawText(lbl, {tx + 3.0f * scale, tr.y + 3.0f * scale}, smallFs * 0.88f, textSec);
                    }
                }

                for (keel::usize i = 0; i < markers.size(); ++i) {
                    const auto& mk = markers[i];
                    if (mk.timeSec < s.viewStartSec || mk.timeSec > s.viewEndSec) continue;
                    const keel::f32 mx = tr.x + keel::as<keel::f32>((mk.timeSec - s.viewStartSec) / viewSpan) * tr.w;
                    const keel::f32 flagW = keel::max(28.0f * scale, sink.MeasureText(mk.label, smallFs * 0.82f).x + 8.0f * scale);
                    const keel::f32 flagH = 13.0f * scale;
                    const Rect flagRect(keel::min(mx, tr.Right() - flagW), tr.y + 1.0f, flagW, flagH);
                    sink.DrawRoundRect(flagRect, 2.5f * scale, mk.color);
                    sink.DrawTriangle({mx, tr.Bottom()}, {mx - 4.0f * scale, tr.Bottom() - 5.0f * scale}, {mx + 4.0f * scale, tr.Bottom() - 5.0f * scale}, mk.color);
                    sink.DrawTextBox(mk.label, flagRect, smallFs * 0.80f, Color(15, 23, 42, 255), 0.5f, 0.5f);
                }

                sink.DrawLine({localBox.x, tr.Bottom()}, {localBox.Right(), tr.Bottom()}, borderCol, 1.0f);
            }

            // 4. Waveform Panel + Amplitude Ruler
            if (lg.wavePlotRect.w > 0.0f && lg.wavePlotRect.h > 2.0f) {
                const Rect wp = lg.wavePlotRect;
                const Rect wr = lg.waveRulerRect;

                if (wr.w > 0.0f) {
                    sink.DrawRect(wr, rulerBg);
                }

                sink.PushClip(wp);

                const keel::f64 samplesInView = viewSpan * keel::as<keel::f64>(sampleRate);
                const keel::f64 samplesPerPixel = samplesInView / keel::as<keel::f64>(keel::max(1.0f, wp.w));

                if (!p->samples.empty() && samplesPerPixel <= 0.35) {
                    sink.DrawRect(wp, isDark ? Color(10, 14, 23, 255) : Color(252, 253, 255, 255));
                    if (o.showGrid) {
                        for (keel::f64 t = firstMajorTime; t <= s.viewEndSec + 1e-9; t += majorTimeStep) {
                            const keel::f32 tx = wp.x + keel::as<keel::f32>((t - s.viewStartSec) / viewSpan) * wp.w;
                            sink.DrawLine({tx, wp.y}, {tx, wp.Bottom()}, gridCol, 1.0f);
                        }
                    }
                    static constexpr keel::StaticArray<keel::f32, 5> kNormLevels = {0.9f, 0.5f, 0.0f, -0.5f, -0.9f};
                    for (keel::f32 lv : kNormLevels) {
                        const keel::f32 gy = wp.y + (0.5f - 0.5f * lv) * wp.h;
                        if (o.showGrid || lv == 0.0f) {
                            sink.DrawLine({wp.x, gy}, {wp.Right(), gy}, (lv == 0.0f) ? textMuted.WithAlpha(120) : subGridCol, 1.0f);
                        }
                    }

                    const Color peakCol = isDark ? Color(56, 189, 248, 215) : Color(2, 132, 199, 220);
                    const Color rmsCol  = isDark ? Color(14, 165, 233, 255) : Color(3, 105, 161, 255);
                    const keel::i64 winOffSigned = keel::as<keel::i64>(winOffsetFrames);
                    const keel::i64 idxStart = keel::max<keel::i64>(
                        winOffSigned,
                        keel::floor_i64(s.viewStartSec * sampleRate) - 1
                    );
                    const keel::i64 idxEnd = keel::min<keel::i64>(
                        winOffSigned + keel::as<keel::i64>(p->samples.size()) - 1,
                        keel::ceil_i64(s.viewEndSec * sampleRate) + 1
                    );
                    Vec2 prevPt{};
                    bool hasPrev = false;
                    for (keel::i64 idx = idxStart; idx <= idxEnd; ++idx) {
                        const keel::f64 tSec = keel::as<keel::f64>(idx) / keel::as<keel::f64>(sampleRate);
                        const keel::f32 sx = wp.x + keel::as<keel::f32>((tSec - s.viewStartSec) / viewSpan) * wp.w;
                        const keel::f32 sy = wp.y + AmplitudeToNormY(p->samples[keel::as<keel::usize>(idx - winOffSigned)], s.waveformGain, o.amplitudeScale) * wp.h;
                        if (hasPrev) {
                            sink.DrawLine(prevPt, {sx, sy}, rmsCol, 1.5f);
                        }
                        if (samplesPerPixel <= 0.18) {
                            const keel::f32 dotR = 2.5f * scale;
                            sink.DrawRoundRect(Rect(sx - dotR, sy - dotR, dotR * 2.0f, dotR * 2.0f), dotR, peakCol);
                        }
                        prevPt = {sx, sy};
                        hasPrev = true;
                    }
                } else if (isGpuSink) {
                    const Color waveBgCol = isDark ? Color(10, 14, 23, 255) : Color(252, 253, 255, 255);
                    sink.DrawRect(wp, waveBgCol);
                    if (o.showGrid && majorTimeStep > 1e-9) {
                        const Color gridOpaque = BlendColorOverOpaque(waveBgCol, gridCol);
                        for (keel::f64 t = firstMajorTime; t <= s.viewEndSec + 1e-9; t += majorTimeStep) {
                            const keel::f32 tx = wp.x + keel::as<keel::f32>((t - s.viewStartSec) / viewSpan) * wp.w;
                            if (tx >= wp.x && tx <= wp.Right()) {
                                sink.DrawRect(Rect(tx, wp.y, 1.0f, wp.h), gridOpaque);
                            }
                        }
                    }
                    static constexpr keel::StaticArray<keel::f32, 5> kNormLevels = {0.9f, 0.5f, 0.0f, -0.5f, -0.9f};
                    const Color subGridOpaque = BlendColorOverOpaque(waveBgCol, subGridCol);
                    const Color zeroLineOpaque = BlendColorOverOpaque(waveBgCol, textMuted.WithAlpha(120));
                    for (keel::f32 lv : kNormLevels) {
                        if (!o.showGrid && lv != 0.0f) continue;
                        const keel::f32 gy = wp.y + (0.5f - 0.5f * lv) * wp.h;
                        sink.DrawRect(Rect(wp.x, gy, wp.w, 1.0f), (lv == 0.0f) ? zeroLineOpaque : subGridOpaque);
                    }
                    if ((!p->samples.empty() || !s.pyramid.overview256.empty()) && totalFrames > 0u) {
                        const Color peakCol = BlendColorOverOpaque(waveBgCol, isDark ? Color(56, 189, 248, 215) : Color(2, 132, 199, 220));
                        const Color rmsCol  = isDark ? Color(14, 165, 233, 255) : Color(3, 105, 161, 255);
                        const Color clipCol = Color(239, 68, 68, 255);
                        const keel::u32 numCols = keel::clamp(keel::round_u32(wp.w), 1u, 2048u);
                        const keel::f32 colW = wp.w / keel::as<keel::f32>(numCols);
                        const keel::f32 clipTickH = keel::max(1.0f, 3.0f * scale);
                        keel::f32 prevMidY = wp.y + wp.h * 0.5f;
                        for (keel::u32 col = 0; col < numCols; ++col) {
                            const keel::f64 t0 = s.viewStartSec + (keel::as<keel::f64>(col) / keel::as<keel::f64>(numCols)) * viewSpan;
                            const keel::f64 t1 = s.viewStartSec + (keel::as<keel::f64>(col + 1u) / keel::as<keel::f64>(numCols)) * viewSpan;
                            const keel::u64 g0 = keel::as<keel::u64>(keel::clamp(t0 * sampleRate, 0.0, keel::as<keel::f64>(totalFrames - 1u)));
                            const keel::u64 g1 = keel::as<keel::u64>(keel::clamp(keel::ceil(t1 * sampleRate), keel::as<keel::f64>(g0 + 1u), keel::as<keel::f64>(totalFrames)));
                            const PeakBucket pk = s.pyramid.QueryGlobalRange(p->samples, winOffsetFrames, totalFrames, g0, g1);
                            const keel::f32 cx = wp.x + keel::as<keel::f32>(col) * colW;
                            const keel::f32 cw = keel::max(1.0f, colW);
                            keel::f32 yTop = wp.y + AmplitudeToNormY(pk.maxVal, s.waveformGain, o.amplitudeScale) * wp.h;
                            keel::f32 yBot = wp.y + AmplitudeToNormY(pk.minVal, s.waveformGain, o.amplitudeScale) * wp.h;
                            if (yBot < yTop + 1.0f) {
                                const keel::f32 avgY = 0.5f * (yTop + yBot);
                                yTop = keel::min(avgY, prevMidY);
                                yBot = keel::max(avgY + 1.0f, prevMidY);
                                prevMidY = avgY;
                            } else {
                                prevMidY = 0.5f * (yTop + yBot);
                            }
                            sink.DrawRect(Rect(cx, yTop, cw, keel::max(1.0f, yBot - yTop)), peakCol);
                            if (o.showRms && pk.rmsVal > 1e-4f) {
                                const keel::f32 rmsTop = wp.y + AmplitudeToNormY(pk.rmsVal, s.waveformGain, o.amplitudeScale) * wp.h;
                                const keel::f32 rmsBot = wp.y + AmplitudeToNormY(-pk.rmsVal, s.waveformGain, o.amplitudeScale) * wp.h;
                                if (rmsBot > rmsTop + 1.0f) {
                                    sink.DrawRect(Rect(cx, rmsTop, cw, rmsBot - rmsTop), rmsCol);
                                }
                            }
                            if (pk.maxVal >= 0.999f) {
                                sink.DrawRect(Rect(cx, wp.y, cw, keel::min(clipTickH, wp.h)), clipCol);
                            } else if (pk.minVal <= -0.999f) {
                                sink.DrawRect(Rect(cx, wp.Bottom() - keel::min(clipTickH, wp.h), cw, keel::min(clipTickH, wp.h)), clipCol);
                            }
                        }
                    }
                } else {
                    const keel::u32 wpW = keel::max(1u, keel::round_u32(wp.w));
                    const keel::u32 wpH = keel::max(1u, keel::round_u32(wp.h));
                    s.waveCache.EnsureValid(
                        p->samples,
                        winOffsetFrames,
                        totalFrames,
                        s.pyramid,
                        s.lastSignalFp,
                        sampleRate,
                        s.viewStartSec,
                        s.viewEndSec,
                        s.waveformGain,
                        o.amplitudeScale,
                        o.showRms,
                        o.showGrid,
                        isDark,
                        firstMajorTime,
                        majorTimeStep,
                        scale,
                        gridCol,
                        subGridCol,
                        textMuted.WithAlpha(120),
                        wpW,
                        wpH
                    );
                    if (!s.waveCache.pixels.empty()) {
                        sink.DrawPixels({s.waveCache.pixels, s.waveCache.width, s.waveCache.height}, wp);
                    }
                }

                for (const auto& mk : markers) {
                    if (mk.timeSec < s.viewStartSec || mk.timeSec > s.viewEndSec) continue;
                    const keel::f32 mx = wp.x + keel::as<keel::f32>((mk.timeSec - s.viewStartSec) / viewSpan) * wp.w;
                    sink.DrawLine({mx, wp.y}, {mx, wp.Bottom()}, mk.color.WithAlpha(160), 1.0f);
                }

                sink.PopClip();

                if (o.showAmplitudeRuler && wr.w > 0.0f && wr.h > 24.0f) {
                    static constexpr keel::StaticArray<keel::f32, 5> kNormLevels = {1.0f, 0.5f, 0.0f, -0.5f, -1.0f};
                    sink.PushClip(wr);
                    for (keel::f32 lv : kNormLevels) {
                        const keel::f32 gy = wr.y + (0.5f - 0.5f * lv) * wr.h;
                        sink.DrawLine({wr.Right() - 5.0f * scale, gy}, {wr.Right(), gy}, textMuted, 1.0f);
                        const keel::f32 effAmp = keel::abs(lv) / keel::max(0.01f, s.waveformGain);
                        char lbl[24]{};
                        keel::StringRef lblRef{};
                        if (o.amplitudeScale == AmplitudeScale::dBFS) {
                            if (keel::abs(lv) < 1e-3f) {
                                lblRef = "-inf";
                            } else {
                                const keel::f32 db = 20.0f * keel::log10(keel::max(1e-5f, effAmp));
                                lblRef = keel::format_buf(lbl, "%+.0f dB", db);
                            }
                        } else {
                            lblRef = keel::format_buf(lbl, "%+.2f", lv / keel::max(0.01f, s.waveformGain));
                        }
                        sink.DrawTextBox(lblRef, Rect(wr.x + 2.0f * scale, gy - 7.0f * scale, wr.w - 8.0f * scale, 14.0f * scale),
                                         smallFs * 0.82f, textSec, 1.0f, 0.5f);
                    }
                    sink.PopClip();
                    sink.DrawLine({wr.Right(), wr.y}, {wr.Right(), wr.Bottom()}, borderCol, 1.0f);
                }
            }

            // 5. Spectrogram Panel + Frequency Ruler + Colorbar
            if (lg.specPlotRect.w > 0.0f && lg.specPlotRect.h > 2.0f) {
                const Rect sp = lg.specPlotRect;
                const Rect sr = lg.specRulerRect;
                const Rect cb = lg.colorbarRect;

                if (sr.w > 0.0f) {
                    sink.DrawRect(sr, rulerBg);
                }
                if (cb.w > 0.0f) {
                    sink.DrawRect(cb, rulerBg);
                }

                sink.PushClip(sp);
                if (includeSpecShader) {
                    if (!s.specCache.dbGrid.empty()) {
                        const auto gpuDesc = makeSpecGpuDesc();
                        if (!sink.DrawGpuShaderPass(gpuDesc, true)) {
                            if (!s.specCache.pixels.empty()) {
                                sink.DrawPixels({s.specCache.pixels, SpectrogramCache::kTexW, SpectrogramCache::kTexH}, sp);
                            } else {
                                sink.DrawRect(sp, Color(8, 6, 22, 255));
                            }
                        }
                    } else {
                        sink.DrawRect(sp, Color(8, 6, 22, 255));
                    }
                }

                if (o.showGrid) {
                    for (keel::f64 t = firstMajorTime; t <= s.viewEndSec + 1e-9; t += majorTimeStep) {
                        const keel::f32 tx = sp.x + keel::as<keel::f32>((t - s.viewStartSec) / viewSpan) * sp.w;
                        sink.DrawLine({tx, sp.y}, {tx, sp.Bottom()}, Color(255, 255, 255, 38), 1.0f);
                    }
                }

                const keel::i32 numFreqTicks = keel::max(2, keel::floor_i32(sp.h / (32.0f * scale)));
                for (keel::i32 i = 0; i <= numFreqTicks; ++i) {
                    const keel::f32 normFromBottom = keel::as<keel::f32>(i) / keel::as<keel::f32>(numFreqTicks);
                    const keel::f32 gy = sp.Bottom() - normFromBottom * sp.h;
                    if (o.showGrid && i > 0 && i < numFreqTicks) {
                        sink.DrawLine({sp.x, gy}, {sp.Right(), gy}, Color(255, 255, 255, 38), 1.0f);
                    }
                }

                for (const auto& mk : markers) {
                    if (mk.timeSec < s.viewStartSec || mk.timeSec > s.viewEndSec) continue;
                    const keel::f32 mx = sp.x + keel::as<keel::f32>((mk.timeSec - s.viewStartSec) / viewSpan) * sp.w;
                    sink.DrawLine({mx, sp.y}, {mx, sp.Bottom()}, mk.color.WithAlpha(170), 1.0f);
                }

                sink.PopClip();

                if (o.showFrequencyRuler && sr.w > 0.0f && sr.h > 24.0f) {
                    sink.PushClip(sr);
                    for (keel::i32 i = 0; i <= numFreqTicks; ++i) {
                        const keel::f32 normFromBottom = keel::as<keel::f32>(i) / keel::as<keel::f32>(numFreqTicks);
                        const keel::f32 gy = keel::clamp(sr.Bottom() - normFromBottom * sr.h, sr.y + 6.0f * scale, sr.Bottom() - 6.0f * scale);
                        const keel::f32 freq = NormalizedYToFreqHz(normFromBottom, s.viewMinFreqHz, s.viewMaxFreqHz, o.frequencyScale);
                        sink.DrawLine({sr.Right() - 5.0f * scale, sr.Bottom() - normFromBottom * sr.h},
                                      {sr.Right(), sr.Bottom() - normFromBottom * sr.h}, textMuted, 1.0f);
                        const auto lbl = FormatFreqTickHz(freq);
                        sink.DrawTextBox(lbl, Rect(sr.x + 2.0f * scale, gy - 7.0f * scale, sr.w - 8.0f * scale, 14.0f * scale),
                                         smallFs * 0.80f, textSec, 1.0f, 0.5f);
                    }
                    sink.PopClip();
                    sink.DrawLine({sr.Right(), sr.y}, {sr.Right(), sr.Bottom()}, borderCol, 1.0f);
                }

                if (o.showColorbar && cb.w > 0.0f && cb.h > 24.0f) {
                    sink.PushClip(cb);
                    sink.DrawLine({cb.x, cb.y}, {cb.x, cb.Bottom()}, borderCol, 1.0f);
                    const Rect barStrip(cb.x + 5.0f * scale, cb.y + 6.0f * scale, 8.0f * scale, keel::max(8.0f, cb.h - 12.0f * scale));
                    DrawColormapBar(sink, barStrip, o.colormap, true, false, 2.0f * scale, borderCol);

                    const keel::i32 dbTicks = keel::max(2, keel::floor_i32(barStrip.h / (28.0f * scale)));
                    for (keel::i32 i = 0; i <= dbTicks; ++i) {
                        const keel::f32 frac = keel::as<keel::f32>(i) / keel::as<keel::f32>(dbTicks);
                        const keel::f32 dbVal = o.dbCeil - frac * (o.dbCeil - effFloor);
                        const keel::f32 ty = keel::clamp(barStrip.y + frac * barStrip.h, cb.y + 6.0f * scale, cb.Bottom() - 6.0f * scale);
                        char lbl[16]{};
                        const keel::StringRef lblRef = keel::format_buf(lbl, "%.0f", dbVal);
                        sink.DrawTextBox(lblRef, Rect(barStrip.Right() + 2.0f * scale, ty - 6.0f * scale, cb.Right() - barStrip.Right() - 3.0f * scale, 12.0f * scale),
                                         smallFs * 0.78f, textMuted, 0.0f, 0.5f);
                    }
                    sink.PopClip();
                }
            }

            // 6. Horizontal Splitter Bar (Static base state)
            if (lg.splitterRect.w > 0.0f && lg.splitterRect.h > 0.0f) {
                const Color splitBg = isDark ? Color(24, 34, 52, 255) : Color(218, 226, 236, 255);
                sink.DrawRect(lg.splitterRect, splitBg);
                sink.DrawLine({lg.splitterRect.x, lg.splitterRect.y}, {lg.splitterRect.Right(), lg.splitterRect.y}, borderCol, 1.0f);
                sink.DrawLine({lg.splitterRect.x, lg.splitterRect.Bottom()}, {lg.splitterRect.Right(), lg.splitterRect.Bottom()}, borderCol, 1.0f);
                const keel::f32 pillW = 36.0f * scale;
                const keel::f32 pillH = 2.5f * scale;
                const Rect pillRect(
                    lg.splitterRect.x + (lg.splitterRect.w - pillW) * 0.5f,
                    lg.splitterRect.y + (lg.splitterRect.h - pillH) * 0.5f,
                    pillW,
                    pillH
                );
                sink.DrawRoundRect(pillRect, pillH * 0.5f, textMuted);
            }
        };

        auto* gpuLayer = (!c.UsesCpuFramebuffer()) ? c.QueryRetainedLayerCanvas() : nullptr;
        if (gpuLayer != nullptr) {
            c.DrawRoundRect(box, rad, bgSurface, Color::Transparent(), 0.0f);
            c.PushClip(box.Inset(keel::max(1.0f, borderW)));
            if (g.specPlotRect.w > 0.0f && g.specPlotRect.h > 2.0f) {
                c.PushClip(g.specPlotRect);
                if (!s.specCache.dbGrid.empty()) {
                    const auto gpuDesc = makeSpecGpuDesc();
                    if (!c.DrawGpuShaderPass(gpuDesc, false)) {
                        c.DrawRect(g.specPlotRect, Color(8, 6, 22, 255));
                    }
                } else {
                    c.DrawRect(g.specPlotRect, Color(8, 6, 22, 255));
                }
                c.PopClip();
            }

            const keel::u64 layerKey = keel::hash_args(keel::StringRef("SignalView.PassA"), n->id.value);
            bool layerDrawn = gpuLayer->DrawCachedLayer(layerKey, staticKey, box);
            if (!layerDrawn) {
                DrawList localList;
                localList.Reset();
                DrawListRecorder rec(localList, &c);
                rec.Begin(keel::max(1u, keel::round_u32(box.w)), keel::max(1u, keel::round_u32(box.h)), c.GetScale());
                drawStaticOverlay(rec, Rect(0.0f, 0.0f, box.w, box.h), /*includeSpecShader=*/false);
                if (gpuLayer->BakeCachedLayer(layerKey, staticKey, {box.w, box.h}, localList)) {
                    layerDrawn = gpuLayer->DrawCachedLayer(layerKey, staticKey, box);
                }
                if (!layerDrawn) {
                    drawStaticOverlay(c, box, /*includeSpecShader=*/false);
                }
            }
            c.PopClip();
            if (borderW > 0.0f && borderCol.a > 0u) {
                c.DrawRoundRect(box, rad, Color::Transparent(), borderCol, borderW);
            }
        } else {
            bool restoredFromCache = false;
            if (s.baseLayerCache.valid && s.baseLayerCache.cacheKey == staticKey) {
                if (c.RestoreRegion(box, {s.baseLayerCache.pixels, s.baseLayerCache.width, s.baseLayerCache.height})) {
                    restoredFromCache = true;
                    if (g.specPlotRect.w > 0.0f && g.specPlotRect.h > 2.0f && !s.specCache.dbGrid.empty()) {
                        c.PushClip(g.specPlotRect);
                        const auto gpuDesc = makeSpecGpuDesc();
                        c.DrawGpuShaderPass(gpuDesc, false);
                        c.PopClip();
                    }
                }
            }

            if (!restoredFromCache) {
                s.baseLayerCache.valid = false;
                c.DrawRoundRect(box, rad, bgSurface, borderCol, borderW);
                c.PushClip(box.Inset(keel::max(1.0f, borderW)));
                drawStaticOverlay(c, box, /*includeSpecShader=*/true);
                c.PopClip();

                if (c.CaptureRegion(box, s.baseLayerCache.pixels, s.baseLayerCache.width, s.baseLayerCache.height)) {
                    s.baseLayerCache.cacheKey = staticKey;
                    s.baseLayerCache.valid = true;
                }
            }
        }

        // =====================================================================
        // PASS B: Dynamic Overlay Layer (Selection, Playhead, Splitter Hover, Crosshair HUD)
        // =====================================================================
        c.PushClip(box.Inset(keel::max(1.0f, borderW)));

        // 1. Overview dynamic overlays (Selection + Playhead)
        if (o.showOverviewBar && g.overviewRect.w > 0.0f && g.overviewRect.h > 0.0f) {
            const Rect ov = g.overviewRect;
            if (s.selection.active && s.selection.DurationSec() > 1e-6) {
                const keel::f32 sx0 = ov.x + keel::as<keel::f32>(s.selection.MinTimeSec() / totalDur) * ov.w;
                const keel::f32 sx1 = ov.x + keel::as<keel::f32>(s.selection.MaxTimeSec() / totalDur) * ov.w;
                c.DrawRect(Rect(sx0, ov.y, keel::max(1.0f, sx1 - sx0), ov.h), Color(56, 189, 248, 45));
            }
            const keel::f32 phX = ov.x + keel::as<keel::f32>(s.playheadSec / totalDur) * ov.w;
            c.DrawLine({phX, ov.y}, {phX, ov.Bottom()}, Color(239, 68, 68, 230), 1.5f);
        }

        // 2. Time Ruler Playhead triangle
        if (o.showTimeRuler && g.timeRulerRect.w > 0.0f && g.timeRulerRect.h > 0.0f) {
            const Rect tr = g.timeRulerRect;
            if (s.playheadSec >= s.viewStartSec && s.playheadSec <= s.viewEndSec) {
                const keel::f32 px = tr.x + keel::as<keel::f32>((s.playheadSec - s.viewStartSec) / viewSpan) * tr.w;
                const Color phCol(239, 68, 68, 255);
                c.DrawTriangle(
                    {px - 5.5f * scale, tr.Bottom() - 9.0f * scale},
                    {px + 5.5f * scale, tr.Bottom() - 9.0f * scale},
                    {px, tr.Bottom()},
                    phCol
                );
            }
        }

        // 3. Waveform dynamic overlays (Selection + Playhead)
        if (g.wavePlotRect.w > 0.0f && g.wavePlotRect.h > 2.0f) {
            const Rect wp = g.wavePlotRect;
            c.PushClip(wp);
            if (s.selection.active && s.selection.DurationSec() > 1e-6) {
                const keel::f32 sx0 = wp.x + keel::as<keel::f32>((s.selection.MinTimeSec() - s.viewStartSec) / viewSpan) * wp.w;
                const keel::f32 sx1 = wp.x + keel::as<keel::f32>((s.selection.MaxTimeSec() - s.viewStartSec) / viewSpan) * wp.w;
                const Rect selR = Rect(sx0, wp.y, keel::max(1.0f, sx1 - sx0), wp.h).Intersect(wp);
                if (selR.w > 0.0f) {
                    c.DrawRect(selR, Color(56, 189, 248, isDark ? 36 : 45));
                    c.DrawLine({sx0, wp.y}, {sx0, wp.Bottom()}, Color(56, 189, 248, 220), 1.5f);
                    c.DrawLine({sx1, wp.y}, {sx1, wp.Bottom()}, Color(56, 189, 248, 220), 1.5f);
                }
            }
            if (s.playheadSec >= s.viewStartSec && s.playheadSec <= s.viewEndSec) {
                const keel::f32 px = wp.x + keel::as<keel::f32>((s.playheadSec - s.viewStartSec) / viewSpan) * wp.w;
                c.DrawLine({px, wp.y}, {px, wp.Bottom()}, Color(239, 68, 68, 240), 1.5f);
            }
            c.PopClip();
        }

        // 4. Spectrogram dynamic overlays (2D Selection Box + Playhead)
        if (g.specPlotRect.w > 0.0f && g.specPlotRect.h > 2.0f) {
            const Rect sp = g.specPlotRect;
            c.PushClip(sp);
            if (s.selection.active && s.selection.DurationSec() > 1e-6) {
                const keel::f32 sx0 = sp.x + keel::as<keel::f32>((s.selection.MinTimeSec() - s.viewStartSec) / viewSpan) * sp.w;
                const keel::f32 sx1 = sp.x + keel::as<keel::f32>((s.selection.MaxTimeSec() - s.viewStartSec) / viewSpan) * sp.w;
                keel::f32 sy0 = sp.y;
                keel::f32 sy1 = sp.Bottom();
                if (s.selection.hasSpectralBox) {
                    sy0 = sp.Bottom() - FreqHzToNormalizedY(s.selection.MaxFreqHz(), s.viewMinFreqHz, s.viewMaxFreqHz, o.frequencyScale) * sp.h;
                    sy1 = sp.Bottom() - FreqHzToNormalizedY(s.selection.MinFreqHz(), s.viewMinFreqHz, s.viewMaxFreqHz, o.frequencyScale) * sp.h;
                }
                const Rect boxSel(sx0, keel::min(sy0, sy1), keel::max(1.0f, sx1 - sx0), keel::max(1.0f, keel::abs(sy1 - sy0)));
                c.DrawRoundRect(boxSel, 2.0f * scale,
                                Color(56, 189, 248, 36),
                                Color(56, 189, 248, 235),
                                1.5f);
                if (s.selection.hasSpectralBox) {
                    const keel::f32 hs = 4.0f * scale;
                    const Color hc(255, 255, 255, 240);
                    c.DrawRect(Rect(boxSel.x - hs * 0.5f, boxSel.y - hs * 0.5f, hs, hs), hc);
                    c.DrawRect(Rect(boxSel.Right() - hs * 0.5f, boxSel.y - hs * 0.5f, hs, hs), hc);
                    c.DrawRect(Rect(boxSel.x - hs * 0.5f, boxSel.Bottom() - hs * 0.5f, hs, hs), hc);
                    c.DrawRect(Rect(boxSel.Right() - hs * 0.5f, boxSel.Bottom() - hs * 0.5f, hs, hs), hc);
                }
            }
            if (s.playheadSec >= s.viewStartSec && s.playheadSec <= s.viewEndSec) {
                const keel::f32 px = sp.x + keel::as<keel::f32>((s.playheadSec - s.viewStartSec) / viewSpan) * sp.w;
                c.DrawLine({px, sp.y}, {px, sp.Bottom()}, Color(239, 68, 68, 240), 1.5f);
            }
            c.PopClip();
        }

        // 5. Splitter active hover highlight (only drawn when hovered or dragged)
        if (g.splitterRect.w > 0.0f && g.splitterRect.h > 0.0f) {
            const bool splitHover = (s.dragMode == DragMode::Splitter) ||
                                    (p->isHovered && g.splitterRect.Inset(-2.0f).Contains(p->mousePos));
            if (splitHover) {
                c.DrawRect(g.splitterRect, th.palette.accent.WithAlpha(65));
                c.DrawLine({g.splitterRect.x, g.splitterRect.y}, {g.splitterRect.Right(), g.splitterRect.y}, borderCol, 1.0f);
                c.DrawLine({g.splitterRect.x, g.splitterRect.Bottom()}, {g.splitterRect.Right(), g.splitterRect.Bottom()}, borderCol, 1.0f);
                const keel::f32 pillW = 36.0f * scale;
                const keel::f32 pillH = 2.5f * scale;
                const Rect pillRect(
                    g.splitterRect.x + (g.splitterRect.w - pillW) * 0.5f,
                    g.splitterRect.y + (g.splitterRect.h - pillH) * 0.5f,
                    pillW,
                    pillH
                );
                c.DrawRoundRect(pillRect, pillH * 0.5f, th.palette.accent);
            }
        }

        // 5b. Corner Channel Pill Badge (when channelLabel is provided)
        if (!o.channelLabel.empty()) {
            const Rect badgePlot = (g.wavePlotRect.w > 0.0f && g.wavePlotRect.h > 2.0f)
                ? g.wavePlotRect
                : g.specPlotRect;
            if (badgePlot.w > 40.0f && badgePlot.h > 20.0f) {
                const keel::f32 pillFs = smallFs * 0.86f;
                const keel::f32 pillW = c.MeasureText(o.channelLabel.text, pillFs).x + 14.0f * scale;
                const keel::f32 pillH = 19.0f * scale;
                const Rect pillRect(badgePlot.x + 8.0f * scale, badgePlot.y + 6.0f * scale, pillW, pillH);
                c.DrawRoundRect(pillRect, 4.0f * scale, Color(15, 23, 42, 215), Color(71, 85, 105, 200), 1.0f);
                c.DrawTextBox(o.channelLabel.text, pillRect, pillFs, Color(226, 232, 240, 255), 0.5f, 0.5f);
            }
        }

        // 6. Synchronized Crosshair & Live Telemetry HUD
        if (o.showCrosshair && p->isHovered) {
            const bool inWave = g.wavePlotRect.w > 0.0f && g.wavePlotRect.h > 0.0f && g.wavePlotRect.Contains(p->mousePos);
            const bool inSpec = g.specPlotRect.w > 0.0f && g.specPlotRect.h > 0.0f && g.specPlotRect.Contains(p->mousePos);
            if (inWave || inSpec) {
                const Rect activePlot = inSpec ? g.specPlotRect : g.wavePlotRect;
                const Color crossCol(248, 250, 252, 165);

                if (g.wavePlotRect.h > 2.0f) {
                    c.DrawLine({p->mousePos.x, g.wavePlotRect.y}, {p->mousePos.x, g.wavePlotRect.Bottom()}, crossCol, 1.0f);
                }
                if (g.specPlotRect.h > 2.0f) {
                    c.DrawLine({p->mousePos.x, g.specPlotRect.y}, {p->mousePos.x, g.specPlotRect.Bottom()}, crossCol, 1.0f);
                }
                c.DrawLine({activePlot.x, p->mousePos.y}, {activePlot.Right(), p->mousePos.y}, crossCol, 1.0f);

                const keel::f32 normX = keel::clamp((p->mousePos.x - activePlot.x) / keel::max(1.0f, activePlot.w), 0.0f, 1.0f);
                const keel::f64 curT = s.viewStartSec + keel::as<keel::f64>(normX) * viewSpan;
                const keel::u64 gSampleIdx = (totalFrames > 0u)
                    ? keel::min(totalFrames - 1u, keel::round_u64(curT * sampleRate))
                    : 0u;
                const keel::usize sampleIdx = keel::as<keel::usize>(gSampleIdx);
                const keel::f32 amp = (!p->samples.empty() && gSampleIdx >= winOffsetFrames &&
                                       (gSampleIdx - winOffsetFrames) < p->samples.size())
                    ? p->samples[keel::as<keel::usize>(gSampleIdx - winOffsetFrames)]
                    : 0.0f;
                const keel::f32 ampDb = 20.0f * keel::log10(keel::max(1e-6f, keel::abs(amp)));

                char hudBuf[192]{};
                keel::StringRef hudRef{};
                if (inSpec) {
                    const keel::f32 normYTop = keel::clamp((p->mousePos.y - g.specPlotRect.y) / keel::max(1.0f, g.specPlotRect.h), 0.0f, 1.0f);
                    const keel::f32 freqHz = NormalizedYToFreqHz(1.0f - normYTop, s.viewMinFreqHz, s.viewMaxFreqHz, o.frequencyScale);
                    const keel::f32 specDb = s.specCache.SampleDbAt(normX, normYTop);
                    const auto note = FreqToPitchNote(freqHz);
                    hudRef = keel::format_buf(hudBuf,
                                              "t: %.4fs (#%zu)  |  f: %.0f Hz%s  |  P: %+.1f dB",
                                              curT, sampleIdx, freqHz,
                                              note.c_str(),
                                              specDb);
                } else {
                    hudRef = keel::format_buf(hudBuf,
                                              "t: %.4fs (#%zu)  |  Amp: %+.4f (%+.1f dBFS)  |  Gain: %.1fx",
                                              curT, sampleIdx, amp, ampDb, s.waveformGain);
                }

                const keel::f32 hudFs = smallFs * 0.88f;
                const keel::f32 textW = c.MeasureText(hudRef, hudFs).x;
                const keel::f32 hudW = textW + 16.0f * scale;
                const keel::f32 hudH = 20.0f * scale;
                const Rect hudRect(activePlot.Right() - hudW - 8.0f * scale, activePlot.y + 6.0f * scale, hudW, hudH);
                if (hudRect.x >= activePlot.x + 4.0f) {
                    c.DrawRoundRect(hudRect, 4.0f * scale, Color(15, 23, 42, 225), Color(71, 85, 105, 200), 1.0f);
                    c.DrawTextBox(hudRef, hudRect, hudFs, Color(241, 245, 249, 255), 0.5f, 0.5f);
                }
            }
        }

        c.PopClip();
    };

    node->uiSize = activeSize;
    node->disabled = effectiveDisabled;
    node->hovered = baseRes.hovered;
    node->pressed = baseRes.pressed;

    ControlSpec ctrlSpec{};
    ctrlSpec.width = opts.width;
    ctrlSpec.height = opts.height;
    ctrlSpec.defaultWidthMode = SizeMode::Stretch;
    ctrlSpec.defaultHeightMode = SizeMode::Stretch;
    ctrlSpec.minHeight = opts.height.IsFixed() ? opts.height.Dp() : 220.0f;
    Control::SetupNode(ctx, node, ctrlSpec);

    return res;
}

} // namespace guikit

#pragma once

#include "guikit/core/geometry.hpp"
#include "guikit/core/response.hpp"
#include "guikit/core/sizing.hpp"
#include "guikit/graphics/color.hpp"
#include "guikit/graphics/colormap.hpp"
#include "guikit/graphics/icon.hpp"
#include "guikit/style/state_color.hpp"
#include "guikit/style/theme.hpp"
#include "guikit/style/ui_text.hpp"
#include "keel/array.h"
#include "keel/core.h"
#include "keel/optional.h"
#include "keel/ref.h"
#include "keel/sink.h"
#include "keel/string.h"

namespace guikit {

class Context;
class ICanvas;

/// Display mode selecting which sub-panels of `SignalView` are rendered.
enum class SignalDisplayMode : keel::u8 {
    Split = 0,       ///< Synchronized Waveform and Spectrogram panels with draggable splitter
    SpectrogramOnly, ///< Full-height Spectrogram heatmap panel
    WaveformOnly     ///< Full-height Waveform envelope panel
};

/// Vertical arrangement order of the synchronized Waveform and Spectrogram panels.
enum class SignalPanelOrder : keel::u8 {
    WaveformTop = 0,    ///< Waveform on top, Spectrogram on bottom
    SpectrogramTop      ///< Spectrogram on top, Waveform on bottom
};

/// Precomputed peak/RMS envelope bucket for full-file overview rendering on out-of-core streams.
struct SignalOverviewBucket {
    keel::f32 minVal{0.0f};
    keel::f32 maxVal{0.0f};
    keel::f32 rmsVal{0.0f};
};

/// Vertical scale mode for the Waveform amplitude ruler and plot.
enum class AmplitudeScale : keel::u8 {
    dBFS = 0,           ///< Logarithmic decibels full scale (0 dB, -6 dB, -12 dB, -24 dB, -48 dB, -inf)
    Linear              ///< Linear normalized sample amplitude (-1.0 .. 0.0 .. +1.0)
};

/// Vertical frequency scale mode for the Spectrogram frequency ruler and heatmap.
enum class FrequencyScale : keel::u8 {
    Linear = 0,         ///< Linear frequency distribution (0 Hz .. Fs/2)
    Logarithmic         ///< Logarithmic / psychoacoustic frequency distribution (minFreq .. Fs/2)
};

/// Windowing function applied to each Short-Time Fourier Transform (STFT) frame.
enum class FftWindowType : keel::u8 {
    Hann = 0,           ///< Raised-cosine Hann window (balanced main-lobe width & sidelobe roll-off)
    Hamming,            ///< Hamming window (suppressed nearest sidelobe)
    BlackmanHarris,     ///< 4-term Blackman-Harris window (>92 dB sidelobe suppression for high dynamic range)
    Rectangular         ///< Unwindowed rectangular frame (maximum narrow main-lobe, highest spectral leakage)
};

/// Interactive timeline cue marker displayed on the time ruler and across signal panels.
struct SignalMarker {
    keel::f64 timeSec{0.0};
    keel::FixedString<64> label{};
    Color color{245, 158, 11, 255};
};

/// Time and optional 2D spectral selection region (iZotope RX / Adobe Audition style).
struct SignalSelection {
    bool active{false};
    keel::f64 startTimeSec{0.0};
    keel::f64 endTimeSec{0.0};
    bool hasSpectralBox{false};     ///< True when a 2D [t0..t1] x [f0..f1] frequency band is selected
    keel::f32 lowFreqHz{0.0f};
    keel::f32 highFreqHz{0.0f};

    [[nodiscard]] constexpr keel::f64 MinTimeSec() const noexcept {
        return startTimeSec < endTimeSec ? startTimeSec : endTimeSec;
    }
    [[nodiscard]] constexpr keel::f64 MaxTimeSec() const noexcept {
        return startTimeSec > endTimeSec ? startTimeSec : endTimeSec;
    }
    [[nodiscard]] constexpr keel::f64 DurationSec() const noexcept {
        return active ? (MaxTimeSec() - MinTimeSec()) : 0.0;
    }
    [[nodiscard]] constexpr keel::f32 MinFreqHz() const noexcept {
        return lowFreqHz < highFreqHz ? lowFreqHz : highFreqHz;
    }
    [[nodiscard]] constexpr keel::f32 MaxFreqHz() const noexcept {
        return lowFreqHz > highFreqHz ? lowFreqHz : highFreqHz;
    }
    [[nodiscard]] constexpr keel::f32 BandwidthHz() const noexcept {
        return (active && hasSpectralBox) ? (MaxFreqHz() - MinFreqHz()) : 0.0f;
    }
};

/// Configuration options for the autonomous SignalView (Waveform + Spectrogram DAW analyzer) widget.
struct SignalViewOptions {
    // --- Signal & DSP Parameters ---
    keel::f32 sampleRate{48000.0f};
    SignalDisplayMode displayMode{SignalDisplayMode::Split};
    SignalPanelOrder panelOrder{SignalPanelOrder::WaveformTop};
    keel::f32 splitRatio{0.46f};                        ///< Fraction of plot height assigned to top panel [0.0 .. 1.0]
    AmplitudeScale amplitudeScale{AmplitudeScale::dBFS};
    FrequencyScale frequencyScale{FrequencyScale::Linear};
    Colormap colormap{Colormap::Inferno};
    FftWindowType fftWindow{FftWindowType::Hann};
    keel::u32 fftSize{512};                          ///< Radix-2 FFT size (256, 512, 1024, 2048, 4096, 8192)
    keel::f32 dbFloor{-90.0f};                          ///< Spectrogram minimum power floor in dBFS
    keel::f32 dbCeil{0.0f};                             ///< Spectrogram ceiling in dBFS
    keel::f32 waveformGain{1.0f};                       ///< Default vertical amplitude zoom factor (1.0 = 0 dB)

    // --- Visual & Interactive Features ---
    bool showOverviewBar{true};                     ///< Top full-signal minimap navigator with draggable zoom lens
    bool showTimeRuler{true};                       ///< Adaptive time / sample ruler with cue markers
    bool showAmplitudeRuler{true};                  ///< Interactive left amplitude ruler for Waveform (wheel/drag zoom)
    bool showFrequencyRuler{true};                  ///< Interactive left frequency ruler for Spectrogram (wheel/drag zoom)
    bool showColorbar{true};                        ///< Right-hand dBFS heatmap legend & dynamic range adjuster
    bool showGrid{true};                            ///< Time, amplitude, and frequency grid lines
    bool showRms{true};                             ///< Render inner RMS energy core inside peak waveform envelope
    bool showCrosshair{true};                       ///< Synchronized crosshair & live cursor readout HUD
    bool allowSpectralSelection{true};              ///< Enable 2D [time x frequency] marquee box selection on spectrogram
    bool allowMarkerEditing{true};                  ///< Double-click time ruler to add/delete cue markers, drag to move
    UiText channelLabel{};                          ///< Optional compact corner channel pill (e.g. "Ch 1 (L)")

    // --- Optional Two-Way External Bindings ---
    keel::ValueSink<keel::f32> splitRatioBinding{};          ///< Optional external float updated when user drags the splitter
    keel::ValueSink<keel::f32> waveformGainBinding{};        ///< Optional external float updated when user zooms amplitude ruler
    keel::ValueSink<keel::f64> playheadTimeSec{};            ///< Optional external playhead timestamp in seconds
    keel::ValueSink<SignalSelection> selection{};            ///< Optional external time/spectral selection state
    keel::ListSink<SignalMarker> markers{};                  ///< Optional external cue markers list (`Array`, `SmallArray`, `FixedArray`)
    keel::ValueSink<keel::f64> viewStartSecBinding{};        ///< Optional two-way visible time start binding for multi-channel lockstep
    keel::ValueSink<keel::f64> viewEndSecBinding{};          ///< Optional two-way visible time end binding for multi-channel lockstep
    keel::ValueSink<keel::f32> viewMinFreqHzBinding{};       ///< Optional two-way visible min frequency binding for multi-channel lockstep
    keel::ValueSink<keel::f32> viewMaxFreqHzBinding{};       ///< Optional two-way visible max frequency binding for multi-channel lockstep

    // --- Programmatic Camera / View Requests & Out-of-Core Virtual Window ---
    keel::Optional<keel::f64> requestViewStartSec{keel::kNullOpt};
    keel::Optional<keel::f64> requestViewEndSec{keel::kNullOpt};
    keel::Optional<Vec2> requestFreqRangeHz{keel::kNullOpt};
    bool requestResetView{false};
    keel::u64 totalSignalFrames{0};                 ///< Total frames in full recording (`0` = `samples.size()`)
    keel::u64 sampleWindowOffsetFrames{0};          ///< Global frame index corresponding to `samples[0]`
    keel::ArrayRef<SignalOverviewBucket> externalOverview{}; ///< Optional full-file overview envelope for out-of-core streams

    // --- Sizing & Styling ---
    AxisSize width{};                     ///< Horizontal sizing policy (`Auto` -> `Stretch`, `Fit`, or `Fixed(dp)`)
    AxisSize height{SizeMode::Stretch};   ///< Vertical sizing policy (`Stretch` default, `Fit`, or `Fixed(dp)`)
    StateColor background{};
    Border border{};
    UiSize size{UiSize::Md};
    bool disabled{false};
    UiText tooltip{};
};

/// Rich telemetry & interaction response returned by `ui.SignalView(...)`.
struct SignalViewResponse : public Response {
    keel::f64 viewStartSec{0.0};
    keel::f64 viewEndSec{0.0};
    keel::f64 totalDurationSec{0.0};
    keel::usize totalSamples{0};
    keel::f32 splitRatio{0.46f};
    keel::f32 waveformGain{1.0f};
    keel::f32 viewMinFreqHz{0.0f};
    keel::f32 viewMaxFreqHz{24000.0f};
    keel::f64 playheadSec{0.0};
    SignalSelection selection{};

    bool cursorInsidePlot{false};
    keel::f64 cursorTimeSec{0.0};
    keel::usize cursorSampleIndex{0};
    keel::f32 cursorAmplitude{0.0f};
    keel::f32 cursorDbFs{-120.0f};
    keel::f32 cursorFreqHz{0.0f};
    keel::f32 cursorSpectralDb{-120.0f};

    keel::f32 selectionPeakDbFs{-120.0f};
    keel::f32 selectionRmsDbFs{-120.0f};
    keel::f32 selectionCentroidHz{0.0f};

    keel::i32 hoveredMarkerIndex{-1};
    keel::i32 activeMarkerIndex{-1};
};

/// Autonomous DAW-grade Waveform + Spectrogram signal analyzer widget.
class SignalView {
public:
    static SignalViewResponse Run(
        Context& ctx,
        keel::ArrayRef<keel::f32> samples,
        const SignalViewOptions& opts = {},
        keel::CallSite loc = keel::CallSite::current()
    );

    [[nodiscard]] static Vec2 Measure(
        keel::ArrayRef<keel::f32> samples,
        const SignalViewOptions& opts,
        UiSize size,
        ICanvas* canvas = nullptr,
        const UiTheme& theme = {},
        keel::f32 availableWidth = 0.0f
    );
};

} // namespace guikit

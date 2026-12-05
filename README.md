# guikit/signal

Real-time DSP, RF, and Sonar/Radar visualization widgets (`SignalView`, `SonarView`, `WaterfallView`) with hardware OpenGL / WebGL2 GLSL shader underlays and CPU fallbacks for **[GuiKit](https://github.com/guikit/guikit)**.

## SAST Tools

[![PVS-Studio](https://img.shields.io/badge/PVS--Studio-SAST%20Verified-01a8e5?style=for-the-badge)](https://pvs-studio.com/pvs-studio/?utm_source=website&utm_medium=github&utm_campaign=open_source)

[PVS-Studio](https://pvs-studio.com/pvs-studio/?utm_source=website&utm_medium=github&utm_campaign=open_source) - static code analyzer for Enterprise (C, C++, C#, Go, and Java) and Web (JS and TS) development.

## Screenshots

| **Waveform + STFT Spectrogram (`SignalView`)** | **PPI 360° / Sector / B-Scan (`SonarView`)** |
| :---: | :---: |
| ![Signal View](docs/screenshots/signal_view.png) | ![Sonar Radar](docs/screenshots/sonar_radar.png) |

| **RTSA / BTR Spectral Waterfall (`WaterfallView`)** |
| :---: |
| ![Spectral Waterfall](docs/screenshots/waterfall_view.png) |

## Widgets

- **`guikit::signal::SignalView`**: Synchronized time-domain waveform + STFT spectrogram analyzer with GPU shader rendering, colormap selection, zoom/pan, and harmonic cursor readouts.
- **`guikit::signal::SonarView`**: Polar PPI 360°, Sector Wedge, and B-Scan sonar/radar display with TVG, clutter gating, range rings, bearing lines, and target overlays.
- **`guikit::signal::WaterfallView`**: Hardware circular ring-buffer RTSA / BTR spectrum waterfall with time-axis scrolling, dynamic dB floor/ceiling, and DOA target tracking.

## Quick Usage

```cpp
#include "guikit/guikit.hpp"
#include "guikit/signal.hpp"

guikit::signal::SignalView(ui, signalData, {.height = guikit::SizeMode::Stretch});
guikit::signal::SonarView(ui, sonarData, {.height = guikit::SizeMode::Stretch});
guikit::signal::WaterfallView(ui, waterfallData, {.height = guikit::SizeMode::Stretch});
```

## CMake Integration

```cmake
add_subdirectory(guikit)
add_subdirectory(signal)

target_link_libraries(my_app PRIVATE guikit::guikit guikit::signal)
```

For the unified workspace and full **GuiKit Showroom** interactive showcase (`guikit_showroom`), see **[`guikit/bundle`](https://github.com/guikit/bundle)**.

## License

BSD Zero Clause License (`0BSD`). See [LICENSE](LICENSE) for details.

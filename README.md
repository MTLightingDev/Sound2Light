<picture>
  <source media="(prefers-color-scheme: dark)" srcset="src/images/icons/logo-dark.svg">
  <img src="src/images/icons/logo-light.svg" alt="Sound2Light" width="480">
</picture>

# Sound2Light Tool

Sound2Light listens to live audio and turns it into [OSC](https://opensoundcontrol.stanford.edu/) messages for a lighting console. Four adjustable frequency bands, an overall level detector, a silence detector and a tempo (BPM) detector can each drive something on the console: a channel, a submaster, a cue, a macro, an effect rate. The tool can itself be controlled over OSC.

Built-in test signals let you try it without a sound source. With **Live View** switched off, it needs very little processing power during a show.

> **This is the maintained version of Sound2Light.** It continues the original [ETCLabs project](https://github.com/ETCLabs/Sound2Light), which is abandoned: its last release was in July 2018 and its last commit in March 2019. Use this repository for the current source, fixes and issue reports. See [About this project](#about-this-project).

**Built-in message templates:** ETC Eos family, Cobalt 7.2, Cobalt 7.3+, ColorSource, and High End Systems Hog 4. Anything else that accepts OSC can be driven with custom messages.

![Sound2Light main window](doc/screenshot_main_window.png)

## Project status

| | |
|---|---|
| Current version | [![Version](https://img.shields.io/badge/dynamic/regex?url=https%3A%2F%2Fraw.githubusercontent.com%2FMTLightingDev%2FSound2Light%2Fmaster%2Fsrc%2FversionInfo.h&search=VERSION_STRING%20%3D%20%22(%5B0-9.%5D%2B)%22&replace=%241&label=version)](doc/s2l_changelog.md) See the [changelog](doc/s2l_changelog.md). |
| macOS | [![macOS](https://github.com/MTLightingDev/Sound2Light/actions/workflows/macos.yml/badge.svg?branch=master)](https://github.com/MTLightingDev/Sound2Light/actions/workflows/macos.yml?query=branch%3Amaster) Apple Silicon, macOS 26 or later. |
| Windows | [![Windows](https://github.com/MTLightingDev/Sound2Light/actions/workflows/windows.yml/badge.svg?branch=master)](https://github.com/MTLightingDev/Sound2Light/actions/workflows/windows.yml?query=branch%3Amaster) 64-bit, from the Microsoft Store. Not yet checked with live audio. |
| Linux | [![Linux](https://github.com/MTLightingDev/Sound2Light/actions/workflows/linux.yml/badge.svg?branch=master)](https://github.com/MTLightingDev/Sound2Light/actions/workflows/linux.yml?query=branch%3Amaster) Build from source. Not yet checked with live audio. |
| Consoles | OSC output is tested in software. This version has not been checked with every supported console, so test yours before a show. |
| License | [MIT](LICENSE.txt) |

The badges show the last automatic run for `master`. Only releases are built and tested there. For other changes a badge only means that nothing had to run. See [Tests](doc/building.md#tests) for what they cover.

## Install

| System | How to get it |
|---|---|
| Mac | Download the DMG from the [releases page](https://github.com/MTLightingDev/Sound2Light/releases), open it and drag Sound2Light to Applications. The app is signed and notarized, and tells you about new versions. |
| Windows | From the [Microsoft Store](https://apps.microsoft.com/detail/9N5N133G1KKK), which signs the app and keeps it up to date. It is called **Sound 2 Light** there. The releases page has no Windows download. |
| Linux | [Build it from source](doc/building.md) |

## Quick start

1. [Install](#install) Sound2Light.
2. Set up OSC on your console: [Console setup](doc/console-setup.md).
3. In Sound2Light, click the console button in the bar at the top. Click your console in the list, or enter its IP address, protocol and console type. Then click the audio input beside it and choose the sound source. On macOS, allow microphone access when asked.
4. Check the console button in the bar at the top. With TCP it says if the console is connected.
5. Play some audio, or choose **Test: Music 128 BPM** as the input to try it without a sound source. Leave **Auto Gain** on so the level sets itself.
6. Click **Not assigned** under **Bass**, choose a target such as a submaster, and click **Apply**. Hold **Test** below it to check that the console responds.
7. Drag the Bass slider until the band lights up on the beat.

Continue with the [User guide](doc/user-guide.md).

## Documentation

| Document | For | Contents |
|---|---|---|
| [User guide](doc/user-guide.md) | Operators | Every control, triggers, BPM, presets |
| [Console setup](doc/console-setup.md) | Operators | Network and OSC settings for each console |
| [OSC reference](doc/osc-reference.md) | Programmers | Remote control commands, feedback, message templates |
| [Troubleshooting and known issues](doc/troubleshooting.md) | Everyone | Symptoms, fixes, known limits and workarounds |
| [Files and preset format](doc/file-formats.md) | Advanced users | Where settings live and what each key means |
| [Building from source](doc/building.md) | Developers | Dependencies, build steps, packaging |
| [Architecture](doc/architecture.md) | Developers | Signal chain, classes, how to extend |
| [Changelog](doc/s2l_changelog.md) | Everyone | Version history |
| [Privacy policy](doc/privacy.md) | Everyone | What the app does with audio and network access |

`doc/Interactive Demo/` contains a demo with a preset, Eos show files and instructions in English and German.

## About this project

Sound2Light was created at ETCLabs, Electronic Theatre Controls' open-source collection. This repository began as a fork of that project, keeps its full commit history, and is now developed independently.

| Project | Status |
|---|---|
| **This repository** | Maintained. The most current version of Sound2Light. |
| [ETCLabs/Sound2Light](https://github.com/ETCLabs/Sound2Light) | Abandoned and no longer supported. Its 2018 downloads do not contain the fixes made here. |
| [ETCLabs/LuminosusEosEdition](https://github.com/ETCLabs/LuminosusEosEdition) | A separate Eos companion app with some sound-to-light features. Abandoned and no longer supported: its own description says "not maintained anymore". |

**This is unofficial software.** It is not made, endorsed or supported by Electronic Theatre Controls, and ETC Support cannot help with it. ETC, Eos, Cobalt, ColorSource and Hog are names of their respective owners and are used only to describe compatibility.

### Credits

- **Original software:** Copyright (c) 2016 Electronic Theatre Controls, Inc. Written by Tim Henning and Hendrik Noeller at ETCLabs.
- **Changes since the fork:** Copyright (c) 2025 Proactive LLC. Developed by [MTLightingDev](https://github.com/MTLightingDev).
- **FFT:** the FFTReal library in `src/ffft/`, by Laurent de Soras.
- **Console search:** two files of [EosSyncKit](https://github.com/MTLightingDev/EosSyncKit) in `third_party/EosSyncKit/`, MIT License, Copyright (c) 2026 Proactive LLC.

The code of Sound2Light is under the MIT license, see [LICENSE.txt](LICENSE.txt). This project has no connection to ETC, but it contains their code. The MIT license requires their copyright and license notices to stay in all copies, so keep both copyright lines if you reuse this code. Used libraries are listed in the [third-party notices](packaging/licenses/THIRD-PARTY-NOTICES.txt).

## Contributing

Bug reports, fixes and new features are welcome in this repository. Please do not report problems with this version to ETC or ETCLabs. Start with [Building from source](doc/building.md) and [Architecture](doc/architecture.md).

Please don't open a public issue for security problems. [Report them privately](https://github.com/MTLightingDev/Sound2Light/security/advisories/new) instead.

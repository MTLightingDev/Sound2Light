# Building from source

## Requirements

- CMake 3.16 or later and a C++17 compiler
- **Qt 5.15** with the modules Core, Qml, Quick, QuickWidgets, Multimedia, Network and Widgets
- The QML modules Qt Quick Controls 1, Dialogs, Layouts, PrivateWidgets and `Qt.labs.folderlistmodel`

**Qt 6 will not work** without porting. The interface uses Qt Quick Controls 1, and the audio input uses `QAudioInput` and `QAudioDeviceInfo` in their Qt 5 form.

All other code, including the FFTReal library in `src/ffft/`, is in the repository.

### Status of each platform

| Platform | Status |
|---|---|
| macOS 26 or later, Apple Silicon | Built, packaged and tested with Qt 5.15 from Homebrew |
| Windows, 64-bit | Built, packaged and tested automatically with Qt 5.15.2 and Visual Studio. Not yet checked with live audio. |
| Linux | Built and tested automatically on Ubuntu 24.04. Not yet checked with live audio. There is no packaging script. |

Intel Macs and older macOS versions are not supported.

Homebrew will [disable its Qt 5 package](https://formulae.brew.sh/formula/qt@5) on May 19, 2027. After that, building on a Mac needs another source of Qt 5, or a port to Qt 6.

## macOS

```bash
brew install cmake qt@5
git clone https://github.com/MTLightingDev/Sound2Light.git
cd Sound2Light
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
open build/Sound2Light.app
```

Qt from Homebrew is found automatically. For another Qt installation, add `-DCMAKE_PREFIX_PATH=<path to Qt 5>`.

## Windows

Install Qt 5.15 and a matching compiler (MSVC or MinGW), then run in a Qt command prompt:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH=<path to Qt 5>
cmake --build build --config Release
```

## Linux (Debian, Ubuntu)

```bash
sudo apt-get install build-essential cmake qtbase5-dev qtdeclarative5-dev \
  qtmultimedia5-dev libqt5multimedia5-plugins \
  qml-module-qtquick2 qml-module-qtquick-window2 \
  qml-module-qtquick-controls qml-module-qtquick-dialogs \
  qml-module-qtquick-layouts qml-module-qtquick-privatewidgets \
  qml-module-qt-labs-folderlistmodel qml-module-qt-labs-settings

git clone https://github.com/MTLightingDev/Sound2Light.git
cd Sound2Light
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
./build/Sound2Light
```

## Packaging

The `package_app` target creates a package that also runs on computers without Qt:

```bash
cmake --build build --config Release --target package_app
```

The result is in `build/package`: a DMG on macOS, a ZIP file on Windows. Packaging stops with an error if a required Qt module is missing.

On Windows, the `package_store` target also creates an MSIX package for the Microsoft Store. See [Publishing in the Microsoft Store](../packaging/windows/store/README.md).

### macOS signing

- The app is only signed ad hoc by default. macOS then blocks a downloaded copy until the user allows it in *System Settings > Privacy & Security*.
- To avoid this, set `-DCODESIGN_IDENTITY=<Developer ID identity>` and `-DNOTARY_PROFILE=<notarytool profile>`. The app and the DMG are then signed and notarized. `release.sh` does this for releases.
- If the Qt libraries need a newer macOS version than the app, so does the package. The required version is shown at the end of the packaging.

## The qmake project

`src/S2L.pro` is the older project file. It still compiles, with a harmless warning about a missing `QCircularBuffer.h`, but CMake is the supported way to build. **Do not use qmake for a macOS app:** its bundle has no microphone permission text, which macOS requires before an app may use audio input.

`src/sound2light_installer_data_windows.zip` holds the original Windows installer project from 2016, including an old build. It is kept for reference and is not used.

## Icon and logo

The drawings are the SVG files in `src/images/icons/`. After changing them, run `src/images/icons/make.sh` on a Mac to create the icon files, splash screen and About image again.

## Making a release

1. Set `VERSION_STRING` in `src/versionInfo.h`. The app bundle and package names use it too.
2. Increase `SETTINGS_FORMAT_VERSION` only if old presets can no longer be read. Files with a lower number are rejected.
3. Update [the changelog](s2l_changelog.md).
4. Write the release notes in `doc/releases/<version>.md`. Users see them before they update.
5. Build the macOS release, then test the DMG in `release/<version>/`. Nothing is published yet.

   ```bash
   packaging/macos/release.sh build
   ```

6. Commit, merge, and tag the commit as `v<version>`.
7. Publish the update for installed copies:

   ```bash
   packaging/macos/release.sh publish
   ```

8. Create the GitHub release for the tag. Attach the DMG and `Sound2Light_<version>_macOS_arm64_symbols.zip`, and use the text in `release/<version>/github-release.md`.
9. Submit the Windows version, see [Publishing in the Microsoft Store](../packaging/windows/store/README.md). Don't attach a Windows package to the GitHub release: it would be unsigned.
10. Download `Debug-symbols-Windows` from the **same workflow run** as the submitted package, and attach it to the GitHub release as `Sound2Light_<version>_Windows_x64_symbols.zip`.

### Debug symbols

A crash report only contains addresses. The debug symbols turn them into function names and line numbers. They only work for the exact build they were made with: building the same commit again is not enough. Files of a workflow run are deleted after 14 days, so the GitHub release is the only permanent place.

The app itself doesn't contain them. The symbol files contain the paths of the build folder, which can include a user name. Check this before you publish symbols that were built on your own computer.

**macOS:** the load address of the app and the addresses in the crashed thread are in the `.ips` file.

```bash
atos -arch arm64 -o Sound2Light.dSYM/Contents/Resources/DWARF/Sound2Light -l <load address> <crash address>
```

**Windows:** open the crash dump in WinDbg, then run:

```text
.sympath+ <folder with Sound2Light.pdb>
.reload
!analyze -v
```

Functions inside Qt can stay without a name, because these are only the symbols of the app.

### Setup for macOS releases

Once, on the Mac that publishes. The settings are in `packaging/macos/release.env`.

- **Certificate:** a *Developer ID Application* certificate in the keychain
- **Notarization:** `xcrun notarytool store-credentials <profile>`
- **Update key:** in the login keychain, account `sound2light`. Its public half is in `packaging/macos/sparkle.pub`. Keep a backup of the private key: without it, installed copies can't be updated any more. Export it with `third_party/Sparkle/bin/generate_keys --account sound2light -x <file>`, and import it on another Mac with `-f <file>`.
- **Storage:** a Linode Object Storage bucket `sound2light` in the region `us-ord-1`, and an access key for it, stored with `aws configure --profile sound2light`

The automatic updates use [Sparkle](https://sparkle-project.org), which is in `third_party/Sparkle`. Only builds with `-DENABLE_UPDATES=ON` contain it.

## Tests

```bash
cmake --build build
ctest --test-dir build --output-on-failure
```

With Visual Studio, add `--config Release` to the first command and `-C Release` to the second. On Windows, the Qt `bin` folder has to be in the `PATH`.

The tests need no audio device or console, and no screen except on Windows, where the `dialogs` suite briefly opens windows. They use their own settings folder, so your settings and presets are not changed.

| Suite | Covers |
|---|---|
| `osc` | OSC over UDP and TCP, both TCP formats, reconnecting |
| `triggers` | On and off messages, muting, remote control |
| `presets` | Saving, loading, resetting, unsaved changes |
| `dialogs` | The main window and all dialogs, message templates of each console type |
| `diagnostics` | The log and the diagnostic report, hiding addresses and the home folder |
| `audio` | Generated tones and beats and the built-in test signals, from the audio samples to the OSC message |

To add a suite, create `tests/tst_<name>.cpp` and add the name in `tests/CMakeLists.txt`.

### Automatic builds

GitHub builds the project and runs the tests on macOS, Windows and Linux, for each pull request and each change of `master`. The files are in `.github/workflows/`. The macOS run also keeps an unsigned test package for 14 days, the Windows run the package for the Microsoft Store and its debug symbols. Neither is a release. Windows users should install from the Store, because only that version is signed.

### What to check by hand

The automatic tests can't check these, so do it before a release:

1. Start the packaged app on a computer without Qt.
2. Select an audio input and play music. On macOS, allow microphone access when asked.
3. Choose a target in the menus of the OSC dialogs. macOS uses its own menus there, which the tests don't.
4. Connect to a console and check that triggers and tempo arrive.

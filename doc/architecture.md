# Architecture

Sound2Light is a Qt 5 application. The processing is in C++ and the interface in QML. All of it is in `src/`.

## Signal chain

**Audio input** (whenever the device has data)

```
QAudioInputWrapper → MonoAudioBuffer
```

**Triggers** (44 times a second)

```
MonoAudioBuffer → FFTAnalyzer → ScaledSpectrum → TriggerGenerator → TriggerFilter → OSCNetworkManager
```

**Tempo** (20 times a second, tempo calculated on every fifth call)

```
MonoAudioBuffer → BPMDetector → BPMOscControler → OSCNetworkManager
```

**Display** (30 times a second, only with Live View and while the window is not minimized)

```
MainController::displayUpdate() → PlotItem, level indicators
```

**Remote control** (when a message arrives)

```
OSCNetworkManager → OSCMessage → OSCMapping → MainController
```

Everything is driven by timers and signals in the Qt event loop, with no worker threads in the project's own code. Slow work in any step, including drawing, therefore delays the interface and the output.

## Classes

| Class | Role |
|---|---|
| `MainController` | Creates and connects everything, handles presets and settings, and is the `controller` object in QML |
| `AudioInputInterface`, `QAudioInputWrapper` | Audio device access, and its Qt Multimedia implementation |
| `TestSignal` | Generates the metronome and the music that `QAudioInputWrapper` offers next to the devices |
| `MonoAudioBuffer` | Mixes the input to mono and keeps the last 16384 samples |
| `FFTAnalyzer` | 4096-sample FFT with a Hann window. Calls the triggers and applies Lowest band wins. |
| `BasicFFTInterface`, `FFTRealWrapper` | FFT interface, and its FFTReal implementation |
| `ScaledSpectrum` | Turns the FFT result into 200 logarithmic steps from 20 Hz to 22.05 kHz. Applies gain, compression, dB conversion and Auto Gain. |
| `TriggerGenerator` | Compares a level with the threshold and sends continuous level messages |
| `TriggerFilter` | Applies On Delay, Off Delay and Max on time, and sends On and Off messages |
| `TriggerOscParameters` | Stores one trigger's messages |
| `TriggerGuiController` | Exposes one trigger to QML |
| `BPMDetector` | Finds the tempo, and with `findBeat()` the time of the last beat |
| `BeatTracker` | Counts the beats from these results, and ignores single wrong ones |
| `BPMTapDetector` | Tapped and typed tempo |
| `BPMOscControler` | Fills in the tempo placeholders and sends the messages |
| `SyncController` | Keeps all chosen effects on the beat, which comes from the `BeatTracker` or from a press. Also the settings of the tap button at the console |
| `EffectSync` | Keeps one Eos effect on the beat. It adds up the speeds it has sent to know the position of the effect, see the comment in `EffectSync.h` |
| `PlotItem` | Draws the spectrum and the waveform with the graphics card |
| `OSCNetworkManager` | UDP and TCP sockets, framing, reconnecting |
| `MessageLog` | Recorded messages, and the filtered list for the OSC Monitor |
| `AboutInfo` | The version, build and license texts for the About and Licenses windows |
| `OSCParser` | ETC's low-level OSC packet reader and writer |
| `OSCMessage` | A received message as Qt types |
| `OSCMapping` | Maps `/s2l/...` commands to actions and sends feedback |

## How key parts work

### Trigger timing

`TriggerGenerator` reports when the level crosses the threshold. `TriggerFilter` turns that into messages with three single-shot timers:

- Rising: start the On Delay timer. When it ends, send *On* and start the Max on time timer if one is set.
- Falling: cancel a pending *On*. If the output is on, start the Off Delay timer. When it ends, send *Off*.
- Max on time ends: send *Off*, whatever the level.

Level messages do not pass through `TriggerFilter`, so delays do not affect them. Each class has its own mute flag, so set both whenever the mute state changes, as `TriggerGenerator::setMute()` does.

`TriggerFilter` remembers the *Off* message that belongs to the last *On* message. `releaseOutput()` sends it when the trigger is muted or the output is switched off, so nothing stays on at the console, even if a preset has replaced the messages in the meantime.

`TriggerGenerator` does the same for levels: it remembers the message that sets the last level target back to its minimum. `TriggerGenerator::releaseOutput()` releases both, and is called for mute, OSC Output off and quit. A level target that is replaced while it is in use, for example by a preset, is released too. When the output is back on, the level is sent again even if it did not change.

When the tool closes, `MainController::onExit()` releases all triggers and then waits up to half a second for TCP to send the messages.

### Finding a console and its ports

`ConsoleFinder` searches the network in its own thread, with EosSyncKit. Eos also advertises old addresses, so the result has a warning for each address that did not accept a connection or belongs to several consoles. `ConnectionCheck` then pings the chosen console with asynchronous sockets, first over TCP and then over UDP. Eos sends its state as soon as a TCP client connects, which shows the framing it uses. It returns the argument of a ping, so each UDP ping contains the port it was sent to, and a reply shows both directions. The UDP port the tool itself uses can't be opened twice, so replies there arrive through `OSCNetworkManager::messageReceived()`.

### Lowest band wins

`FFTAnalyzer::calculateFFT()` goes through the triggers in the order they were added in `MainController::initializeGenerators()`. Once a band is active, the following bands are forced off. The order in that list is therefore the priority.

### Tempo detection

A comment at the top of `BPMDetector.cpp` explains the method in full. In short:

1. Measure how much the spectrum rises between overlapping 2048-sample windows, 256 samples apart. Keep five seconds of these values.
2. Pick out peaks as onsets.
3. Look for evenly spaced series of onsets, allowing for a missing one.
4. Take the strongest series, compare it with recent results, and accept it only when more than 75 % of the recent values agree.

A tempo is sent only if `m_transmitBpm` is set, which is the **Auto BPM** tick box. `MainController::setAutoBpm()` sets it. `m_bpmActive` is separate: it runs the analysis, which is needed by Auto BPM and by the waveform while Live View is on.

### Drawing

Every change on the screen draws the whole window again, so the number of redraws decides the load. Everything that moves all the time therefore follows the single signal `displayUpdate()`. Don't add a `Timer` or `Animation` that runs all the time, and don't use a QML `Canvas` for something that moves: it is painted by the CPU, and each update draws the window twice.

`PlotItem` gives its graph to the graphics card as triangles. The `software` backend of Qt Quick, which the tests and the Store screenshots use, can't draw these, so `PlotItem` paints a picture there. Change both if you change how a graph looks.

On Windows, `main()` asks Qt for Direct3D (`AA_UseOpenGLES`, through the ANGLE libraries of Qt) unless the user has chosen OpenGL. Some OpenGL drivers keep a processor core busy however little is drawn. This was measured with an NVIDIA driver over Remote Desktop. With OpenGL chosen, Qt still falls back by itself if the driver is not good enough.

### Settings

`QSettings` in INI format stores both the application settings and presets. `savePresetIndependentSettings()` handles the settings for the computer, and `savePresetAs()` and `loadPreset()` handle presets. The keys are listed in [Files and preset format](file-formats.md).

### Undo

`UndoHistory` keeps the last states of all settings that belong to a preset, as maps from `MainController::getPresetValues()`. `onPresetChanged()` compares the current settings with the last state, so new settings only have to be added to `getPresetValues()` and `setPresetValues()` (or `getState()` and `setState()` of `TriggerGuiController`). Changes of the same setting within 0.7 s, or while something is dragged (`setDragging()`), are a single step.

`getUndoValues()` adds the output switch, which is undone but doesn't belong to the preset. `changeAsStep()` makes several changes a single step, such as **Mute all** or a series of taps. Switches are never merged, because on and off again would be a step that does nothing.

A change of a setting in `LIVE_KEYS` is written to all states, so undo leaves it alone unless a whole preset is undone.

`setPresetValues()` must not send a tempo. `applyPresetState()` sends a manual tempo afterwards, but only if nothing except the tempo was undone. It switches the output off before and on after everything else, and `TriggerGenerator::releaseForNewTarget()` releases the old target before the messages are replaced.

## Interface

`qml/main.qml` has the menu bar (`MainMenuBar.qml`), the bar with the state of preset, input, console and output (`TopBar.qml`), and two halves:

- `SpectrumWithControls.qml`: `BPMSettings`, `WavePlot`, `SpectrumPlot` with a `BandpassPreviewInSpectrum` for each band, and the gain controls. Without Live View, `TriggerStatusView` replaces the graphs.
- `TriggerSettingsArea.qml`: `TriggerSettingsLegend` and six `TriggerSettings` columns

`ShowView.qml` covers both halves if `MainController::showView` is on. It uses `TriggerStatusView` with `large` tiles. `graphsVisible` is only true with Live View and without the Show view, and controls the display timer.

`MainController::triggerAreaHeight` is the height the user chose by dragging the divider. The lower half uses it whenever the window is large enough, so a small window does not change it.

`SettingsDialog.qml` only shows the audio input and the console in use. They are chosen in `AudioInputDialog.qml` and `ConsoleDialog.qml`, which the bar also opens. `ConsoleState.qml` describes the connection in words for both.

`GetStartedDialog.qml` has the three first steps, each one in a `SetupStep.qml`. `initAfterQmlIsLoaded()` opens it if there were no settings yet. The messages about a missing audio input are left out then, because the window shows this itself. Its messages for Eos must match the ones of `OscMessagesEosArea.qml`, so that they can be edited there.

`PresetsDialog.qml` lists the files in the preset folder and does everything with presets. `renamePreset()` and `deletePreset()` also update the undo history, so that undo never goes back to a file that is gone. The tests replace `m_moveToTrash`, so they don't fill the Trash.

`NumericInput.qml` is used for all numbers. Buttons don't take the focus, so `MainController::eventFilter()` ends editing when something else is clicked.

`MessageLog` keeps every message and, in a second list, one entry for all level messages to the same address. With only one list, a level trigger would push everything else out within seconds. The code that sends a message says where it comes from with a `MessageLog::Origin`, which is valid until the end of its scope. The model is updated ten times per second and only while the monitor is open.

`OscMessageDialog.qml` is a tool window that belongs to the main window, so it stays in front without blocking it. `openDialog()` calls its `request()` function if it is already open. The form of each console type doesn't know if it was edited, so the window compares `getMessages()` with the result it had after loading. Everything that `getMessages()` returns must therefore depend on the controls of the form only.

`LicensesDialog.qml` shows the files in `packaging/licenses` and `packaging/macos/licenses`, which are also part of every package. To add a library, add its notice there, and its license text also to `src/licenses.qrc` or `src/licenses-macos.qrc`. About only shows the copyright of Sound2Light itself.

Dialogs are loaded by `MainController::openDialog()`, which shows an error message if a file or QML module is missing. On macOS, dialogs with drop-down lists must not be modal, because native menus are disabled while a modal window is open. Reusable controls are in `qml/style/`. All web addresses are in `qml/links.js`. QML reaches the C++ side through the global objects `controller`, `bassController`, `loMidController`, `hiMidController`, `highController`, `envelopeController` and `silenceController`.

## Extending the tool

### Add a console type

1. Create `qml/OscMessages<Name>Area.qml`. The simplest starting point is a copy of `OscMessagesColorSourceArea.qml`.
2. In each message type, implement `getMessages()`, which returns `on`, `off`, `level`, `levelMin`, `levelMax` and `shortText`, and `restoreFromMessages()`, which fills the fields from stored messages.
3. Add the file to `qml.qrc`.
4. Add the name to `consoleTypes` in `ConsoleDialog.qml`.
5. Add a case to `updateConsoleType()` in `OscMessageDialog.qml`.
6. For tempo support, create a matching `BPMOscMessages<Name>Area.qml` and add it to `qml.qrc` and `BPMOscMessageDialog.qml`. Otherwise the "Unsupported Console" page is shown.

### Add a remote command

1. Add a branch to `OSCMapping::handleMessage()`. Matching is by the **start** of the address, so put longer addresses before shorter ones: `/s2l/enabled/toggle` comes before `/s2l/enabled`.
2. Use `msg.isTrue()` for on/off values.
3. Send feedback under `/s2l/out/` with `forced` set to `true`, so it is sent even when the output is off.
4. If the state should be reported on connection, add it to `sendCurrentState()`.
5. Document it in the [OSC reference](osc-reference.md).

### Add a preset value

Add it to both `savePresetAs()` and `loadPreset()`, with a default for older presets, and to `resetPreset()`. Emit the matching `...Changed` signal so the interface updates.

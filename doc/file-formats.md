# Files and preset format

## Locations

| | Application settings | Preset folder |
|---|---|---|
| Windows | `%APPDATA%\ETC\Sound2Light.ini` | `%APPDATA%\ETC\Sound2Light\` |
| macOS | `~/.config/ETC/Sound2Light.ini` | `~/Library/Application Support/ETC/Sound2Light/` |
| Linux | `~/.config/ETC/Sound2Light.ini` | `~/.local/share/ETC/Sound2Light/` |

The macOS and Linux paths were checked on a running build. The Windows paths follow from the standard Qt locations the code asks for. Older ETCLabs versions use the same folders.

| File | Purpose |
|---|---|
| `Sound2Light.ini` | Network, audio device, Live View, graphics and window settings (including whether the trigger values are shown, and the divider) for this computer |
| `*.s2l` | Presets |
| `autosave.ats` | Current state, in preset format. Written at startup, a few seconds after a change, and on exit. |
| `logs/app.log`, `app.1.log`, `app.2.log` | Log of the app, newest first, at most about 1 MB each |
| `logs/app.lock` | Exists while the app runs. If it is left over, the app did not close normally. |

The `logs` folder is in the preset folder on macOS and Linux, and in `%LOCALAPPDATA%\ETC\Sound2Light\` on Windows. The version from the Microsoft Store may keep it in a private folder of the app. To read the log, use *Settings > Save Diagnostic Report*. You can delete the folder while the tool is closed.

To move presets to another computer, copy the `.s2l` files into its preset folder. To back up everything, copy both locations while the tool is closed.

To return to a clean state, close the tool and rename `Sound2Light.ini` and `autosave.ats`.

## Preset format

Presets are INI text files. A file with `formatVersion` missing or below 1 is ignored without a message. Keys left out of a file are not kept at their current value: most become 0, off or empty.

### `[General]`

| Key | Type | Meaning |
|---|---|---|
| `formatVersion` | Integer | Must be `1` |
| `version`, `changedAt` | Text | Information only |
| `consoleType` | Text | `Eos`, `Cobalt 7.2`, `Cobalt 7.3+`, `ColorSource`, `Hog 4` |
| `fftGain` | Number | Gain, 0.01–100 |
| `fftCompression` | Number | Compressor, 0.01–10 |
| `agcEnabled` | Boolean | Auto Gain |
| `dbConversion` | Boolean | Convert to dB |
| `lowSoloMode` | Boolean | Lowest band wins |
| `autoBpm` | Boolean | Auto BPM (default `false`) |
| `waveformVisible` | Boolean | Waveform (default `true`) |

### `[bass]`, `[loMid]`, `[hiMid]`, `[high]`, `[envelope]`, `[silence]`

`envelope` is the Level trigger.

| Key | Type | Meaning |
|---|---|---|
| `threshold` | 0–1 | Threshold |
| `midFreq` | Hz | Centre frequency (ignored by Level and Silence) |
| `width` | 0–1 | Width as a share of the spectrum. 0.1 is about one octave. |
| `onDelay`, `offDelay` | Seconds | Delays |
| `maxHold` | Seconds | Max on time. 0 is off. |
| `mute` | Boolean | Mute |
| `osc\onMessage`, `osc\offMessage`, `osc\levelMessage` | Text | Messages, see [syntax](osc-reference.md#message-syntax) |
| `osc\minLevelValue`, `osc\maxLevelValue` | Number | Range for level messages |
| `osc\labelText` | Text | Label on the button in the *Sends* row |

### `[bpm]`

| Key | Type | Meaning |
|---|---|---|
| `Active` | Boolean | Written for older versions and ignored when loading. `autoBpm` and `waveformVisible` decide whether the analysis runs. |
| `Min` | Integer | Range: 0, 50, 75, 100 or 150 |
| `mute` | Boolean | Tempo mute |
| `tapvalue` | Integer | Manual tempo, 0 if none. Sent when the preset loads, unless `autoBpm` or `mute` is on. |
| `osc\count` | Integer | Number of tempo targets |
| `osc\0`, `osc\1`, … | Text | Tempo messages, see [templates](osc-reference.md#tempo-targets) |

### `[sync]`

Effect Sync and the tap button at the console. Presets of older versions don't have this section, the defaults are used then.

| Key | Type | Meaning |
|---|---|---|
| `automatic` | Boolean | Follow the beat of the music while Auto BPM is on (default `true`) |
| `renewMinutes` | Integer | Restart the effects after this many minutes, 0 for never (default 2) |
| `leadTime` | Integer | Time in ms by which everything is sent earlier (default 27) |
| `tapMacro` | Integer | Eos macro that is a tap button, 0 if none (default) |
| `tapDelay` | Integer | Time in ms from pressing its button until the message arrives (default 80) |
| `count` | Integer | Number of effects, up to 20 |

Each effect has these keys, beginning with its index, for example `0\effect`:

| Key | Type | Meaning |
|---|---|---|
| `effect` | Number | Effect number, 0 if none (default) |
| `speed` | Text | Part of the tempo, for example `1/4` (default) for one cycle in 4 beats, or `2/1` for two cycles per beat |
| `restart` | Text | `submaster` (default), `channels`, `messages` or `none` |
| `submaster`, `channels`, `offMessage`, `onMessage` | Integer, text | What is used to restart the effect |

Without `count`, the keys of a single effect are read without an index.

### Example

A Bass trigger that bumps Eos submaster 1:

```ini
[bass]
threshold=0.5
midFreq=80
width=0.1
onDelay=0
offDelay=0
maxHold=0.2
mute=false
osc\onMessage="/eos/user/<USER>/sub/1/fire=1.0"
osc\offMessage="/eos/user/<USER>/sub/1/fire=0.0"
osc\levelMessage=
osc\minLevelValue=0
osc\maxLevelValue=1
osc\labelText=Bump 1
```

This is one section, not a complete preset. Put values that contain `=` or `,` in quotes. The easiest way to write a preset by hand is to save one from the tool and edit a copy.

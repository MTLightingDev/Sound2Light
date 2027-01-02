# Troubleshooting and known issues

- [Troubleshooting](#troubleshooting)
- [Known issues](#known-issues)

This page is for the version in this repository. ETC and ETCLabs do not support it, so please report problems in [this repository](https://github.com/MTLightingDev/Sound2Light/issues).

## Troubleshooting

### Nothing reaches the console

| Check | Fix |
|---|---|
| The console button says *not connected* | TCP is not connected. Check the IP address, port 3032 for Eos, the network cable and any firewall. |
| The *Out* dot flashes green but the console does nothing | Check that the framing matches (TCP 1.0 or 1.1), that OSC receive is enabled on the console, and that the Console Type is right |
| macOS asks about, or has blocked, the local network | Allow Sound2Light in *System Settings > Privacy & Security > Local Network* |
| UDP is selected | The console button says *not confirmed*, because UDP cannot show a failed connection. Check that Tx equals the console's receive port. |
| **Test** works but triggers do not | Check that the button at the top right says **Output on**. Check that the trigger is not muted. |
| The console window says that the console does not answer | Switch on **OSC RX** and **OSC TX** at the console. For UDP, its TX IP address must be this computer. |
| The console window finds nothing, or a console is missing | Click **Search Again**. The search only covers Eos family consoles on the same subnet, and a firewall can block the answers. Typing the address always works. |
| Eos Nomad is on the same computer | Use the address shown in Nomad's network settings, not `127.0.0.1` |

### No spectrum, or it does not move

- If the graphs are missing and each trigger is only a field with its name, switch on **Live View**.
- To find out if the audio device is the cause, click the audio input in the bar at the top and choose **Test: Music 128 BPM**. If the spectrum moves now, check the device.
- "The audio input could not be opened" when the tool starts: connect the device and click **Retry**. **Close** continues without audio.
- "Could not find any input devices": connect a device and click **Retry**. **Yes** uses the test music until the next start, and **No** continues without audio.
- Click the audio input in the bar at the top and choose the right one.
- Check the input level and mute in the operating system.
- Allow microphone access for the app in the Windows or macOS privacy settings. On macOS, restart the tool afterwards.
- Audio devices are listed when that window opens. Reopen it after connecting a device.

### High processor load, or an empty or flickering window (Windows)

- Open **Settings**, choose the other option under **Graphics**, and restart the tool.
- If you can't open the Settings, close the tool and set the environment variable `QT_OPENGL` before you start it. It has priority over the setting. `angle` uses Direct3D, `desktop` uses OpenGL, and `software` works without a graphics driver but needs much more processing power.
- Switch off **Live View** to reduce the load further.

### A trigger never fires, or never releases

- Compare the live level bar with the slider position and move the slider.
- Check **On Delay**. Sounds shorter than the delay are ignored.
- With **Lowest band wins** on, a lower band may be holding it back.
- After a loud sound, **Auto Gain** needs several seconds to raise the gain again. Quieter sounds may not trigger until then.
- If a trigger fires once and then stops, look at **Max on time**. The level must drop below the threshold before it can fire again.

### The tempo is wrong or missing

- Half or double the expected value: choose a different **BPM Range**.
- Dark grey number: no clear beat was found for more than 5 seconds. Tap or type the tempo.
- The tempo is shown but the console does not follow: tick **Auto BPM**, check that **BPM Target** has an entry, and check the tempo mute. On Eos, the console language must be English.

### Synchronized effects are not on the beat

The line at the top of the [Effect Sync](user-guide.md#effect-sync) window says what is missing.

- An effect doesn't start: the list shows **Not set up** if its number, submaster or channels are missing. The output must be on and connected.
- **Looking for the beat** stays: the music has no clear beat, or the tempo is wrong. Choose a different **BPM Range**, or switch **Auto BPM** off and click **Resync** on the first beat.
- The effects run, but begin on the wrong beat of a bar: click **Resync** on the first beat.
- **Resync** corrects the speed, but the effect doesn't begin with its first light: it still runs from somewhere else, for example from a cue as well as from the submaster. It must only run from what is chosen under **Started by**. With **A cue (adjusted by eye)**, it can't begin again.
- All effects are a little late or early: change **Send earlier by**. If this is only so after a press at the console, change the **Button delay** in **Tempo > Tap Button at the Console**.
- A press at the console does nothing: check that **OSC Input** is ticked, that **OSC TX** is on at the console, and that the macro number is the same in the tool.
- A chase looks wrong although it starts on the beat: choose the number of its lights as **Effect speed**.

### Remote commands are ignored

- Tick **OSC Input**.
- Look for a blue **Received** line in the Monitor. If there is none, check the ports and the console's transmit settings.
- `[Invalid]` or "Check Protocol Settings" means the TCP framing does not match.
- `/s2l/enabled` with a *string* `"1"` turns the output **off**. Send a number.

### Reporting a problem

For a security problem, don't open a public issue. [Report it privately](https://github.com/MTLightingDev/Sound2Light/security/advisories/new) instead. For anything else:

1. Open **Settings** and click **Save Diagnostic Report**. If the tool crashed, start it again first: the log of the previous run is kept. Version 1.0.0 doesn't have this button yet.
2. Read the file. Addresses and your home folder are masked, but issues are public, so remove anything else you don't want to share.
3. Open an [issue](https://github.com/MTLightingDev/Sound2Light/issues/new/choose) and drop the file into the form.

For a crash, the report of the operating system helps too. It is not masked, so check it for personal information:

| System | Where to find it |
|---|---|
| macOS | The *Console* app under *Crash Reports*, or `~/Library/Logs/DiagnosticReports/` |
| Windows | *Event Viewer > Windows Logs > Application* |
| Linux | `coredumpctl info`, on systems with systemd |

## Known issues

These apply to version 1.0.5. Problems fixed since the last ETCLabs release are listed in the [changelog](s2l_changelog.md).

### Remote mute commands only toggle

`/s2l/<trigger>/mute` and `/s2l/bpm/mute` flip the state. There is no command to set a mute directly to on or off. See [Mutes](osc-reference.md#mutes).

### Preset names

- A preset name sent as a number over OSC is ignored. Some senders turn `123` into a number, so avoid purely numeric names.
- The displayed name ends at the first dot. `Act 1.5.s2l` appears as `Act 1`.

### Loading a preset can send its tempo

If a preset contains a manual tempo, does not use Auto BPM and the tempo is not muted, the tempo is sent to all its targets as soon as the preset loads.

### Reset keeps the console type

**Reset** does not change the console type. It belongs to the preset, so check it before you save a new one.

### Devices without 44.1 kHz

The analysis assumes 44.1 kHz. The tool asks for this rate and uses it whenever the device allows it. If the device only offers 48 kHz, frequencies and tempo read about 8 % low. **Workaround:** set the device to 44.1 kHz in the operating system.

### macOS blocks the app

Releases are notarized and open normally. macOS blocks a downloaded copy of a test package from an automatic build. Try to open it once, then allow it in *System Settings > Privacy & Security*.

### Not tested yet

The Windows and Linux builds have not been checked with live audio, and this version has not been checked with every supported console.

### Older ETCLabs versions

Version 0.0.3.1.0.2 and earlier contain many problems that are fixed here, and they are no longer supported. Replace them with the current version. Your settings and presets are kept, because both use the same folders.

# User guide

Applies to version 1.0.5 from [this repository](../README.md). Older ETCLabs versions behave differently in places, see the [changelog](s2l_changelog.md).

- [How it works](#how-it-works)
- [Get started](#get-started)
- [Main window](#main-window)
- [Settings](#settings)
- [Setting the audio level](#setting-the-audio-level)
- [Triggers](#triggers)
- [Assigning OSC messages](#assigning-osc-messages)
- [BPM](#bpm)
- [Presets](#presets)
- [OSC Monitor](#osc-monitor)
- [Shortcuts and gestures](#shortcuts-and-gestures)

## How it works

Sound2Light analyses the audio input 44 times a second and shows the result as a spectrum. Six **triggers** watch that spectrum:

| Trigger | Watches |
|---|---|
| Bass, LoMid, HiMid, High | The loudest point inside an adjustable frequency band |
| Level | The loudest point in the whole spectrum |
| Silence | The inverse of Level, so it is high when the input is quiet |

When a trigger's level reaches its **threshold**, the trigger switches on and sends its *On* message. When the level falls below the threshold it sends its *Off* message. A trigger can instead send a continuous value that follows the sound.

A separate BPM detector finds the tempo and sends it to console effects.

## Get started

This window opens at the first start. You can open it again with **Help > Get Started**. The dot at each step turns green when the step works, and you can close the window at any time.

| Step | What to do |
|---|---|
| 1. Hear the music | Choose the audio input and play music. The bar shows the sound as it arrives, before Gain and Auto Gain. Without a sound source, choose the test music. It is not used again at the next start. |
| 2. Reach the console | Click **Find Eos** and choose your console, or type its address and click **Connect**. The tool then looks for the port that works. For other brands, click **Other Brands, Protocol and Ports**, which opens [Console](#console). |
| 3. Move a light | Choose a channel or submaster that may be switched on now. It goes to full while you hold **Hold to Test**, also if the output is off, and to 0 when you let go. **Let Bass Control It** then makes it follow the bass. This replaces what Bass has sent before, and **Undo** brings it back. |

With UDP, step 2 can't turn green unless the console has answered the check, because UDP doesn't tell if anything is listening. If the light reacts, it works.

For other brands than Eos, step 3 is done in the main window: click **Not assigned** under Bass, choose what it sends, and hold **Test**.

## Main window

| Area | Contents |
|---|---|
| Menu bar | **File**: open and save presets, Settings, Exit. **Edit**: Undo, Redo. **Tempo**: [Effect Sync](#effect-sync), [Tap Button at the Console](#tap-button-at-the-console), BPM Target. **View**: Live View, Show View. **Help**: [Get Started](#get-started), this guide, troubleshooting, reporting a problem, website, GitHub repository, licenses, About. On a Mac it is at the top of the screen. |
| Bar at the top | Preset, Undo and Redo, audio input, console, Monitor, view and output |
| Top left | BPM display and controls |
| Top centre | Waveform (optional), spectrum with the four bands. Without Live View: one field for each trigger. |
| Top right | Gain, Compressor, Auto Gain, Convert to dB, Lowest band wins, Live View |
| Bottom left | Show all values, Mute all, OSC Input |
| Bottom | One column for each of the six triggers |

Drag the divider to resize the top and bottom halves. The position is remembered.

### Bar at the top

| Button | Shows | Click |
|---|---|---|
| Preset | Name of the loaded preset. *(edited)* means unsaved changes. | Opens [Presets](#presets) |
| Save | Only visible while there are unsaved changes | Saves the preset |
| Undo, Redo | Point at them to see what would be undone or done again | [Undoes or repeats](#undo-and-redo) the last change |
| Audio input | The device or test signal in use | Opens [Audio input](#audio-input) |
| Console | Console type and connection. Point at it to see the address and ports. | Opens [Console](#console) |
| Monitor | | Opens the [OSC Monitor](#osc-monitor) |
| Show view / Edit view | | Switches to the [Show view](#show-view) and back |
| Output on / Output off | Whether messages are sent to the console | Switches the output |

| Console button | Meaning |
|---|---|
| connected | TCP is connected |
| not connected | TCP is selected but not connected. The tool retries about every 3 seconds. |
| UDP, not confirmed | Messages are sent, but UDP cannot detect whether anything is listening |

The two dots beside it flash green when a message was sent (**Out**) or a valid message arrived (**In**). **Out** is red while TCP is not connected.

### Show view

The Show view is for running a show. It has no thresholds and bands, so nobody can move them by accident. Click **Show view** in the bar at the top, or press Ctrl/Cmd + Shift + L, and do the same to go back. Sound2Light starts with the view you used last.

| Area | Use |
|---|---|
| Presets | Click one to load it. As in the [Presets](#presets) window, it does not ask about unsaved changes, and **Undo** brings them back. |
| Tiles | One for each trigger, with its name and what it sends. A tile lights up while its trigger is on. Click it to mute the trigger, and again to unmute it. |
| Tap | Click in time with the music. This switches **Auto BPM** off, the button beside it switches it on again. |
| Output on / Output off | Switches all messages to the console on or off |

Muting changes the preset, so it is then shown as *(edited)*. The graphs are not drawn in this view, which saves processing power.

### Output and input switches

- **Output on / Output off** turns console messages on or off. When you switch it off, triggers that are on send their *Off* message first, and levels go back to their minimum. The same happens when you close the tool. Status feedback and the **Test** buttons still send when it is off.
- **OSC Input** decides whether incoming remote-control commands are obeyed. Ignored messages still appear in the Monitor.

### Undo and Redo

**Undo** takes back changes of triggers, messages, gain, compressor, the tempo, its range and targets, and also loading or resetting a preset. Muting, **Mute all** and **Output on / Output off** can be undone too. The last 100 steps are kept until you close the tool. A whole drag is one step.

If you tap or type a tempo while **Auto BPM** is on, undo switches **Auto BPM** on again. If you replace a manual tempo, or tick **Auto BPM**, undo brings the manual tempo back and sends it to the console. All taps without a pause of 2 seconds are one step.

The audio input, the console and the waveform are not undone. If you undo loading a preset, the waveform and the console type go back as well.

Changes made by [remote control](osc-reference.md) can be undone in the same way. Point at **Undo** to see what the last change was.

Undo never sends a cue or macro of its own. If it changes the target of a trigger that is on, mutes it or switches the output off, the light that is on is released first. If undo or redo switches the output on or unmutes a trigger, messages are sent again from then on. The triggers then continue with the restored settings.

## Settings

*File > Settings* shows the audio input and the console in use. Click **Change...** to open the window for one of them. The buttons in the [bar at the top](#bar-at-the-top) open the same windows directly.

| Setting | Notes |
|---|---|
| Audio Input | Opens [Audio input](#audio-input) |
| Console | Opens [Console](#console) |
| Graphics | Windows only. `Direct3D` (the default) or `OpenGL`. Applies at the next start. Try the other one if the window stays empty or flickers, or if the tool uses a lot of processing power. |
| Save Diagnostic Report | Saves a text file that helps to find the cause of a problem. Nothing is sent. See [Reporting a problem](troubleshooting.md#reporting-a-problem). |

### Audio input

Click the audio device to listen to, or a [test signal](#test-signals). The change applies at once. The list is read when the window opens, so open it again after connecting a device.

### Console

The upper part lists the Eos family consoles on the network, including ETCnomad. Click one to use its address. The tool then [checks its ports](#finding-the-right-ports) and sets **Console Type** to `Eos`.

A console with an orange note, such as *may not answer*, gave an address that may be out of date or belong to another console. You can still click it. If it does not work, compare the address with the one shown at the console.

The search starts when the window opens if **Console Type** is `Eos`. For the other types, click **Search**. Other brands, and consoles on another subnet, can't be found: type the address instead.

| Setting | Notes |
|---|---|
| Console Type | `Eos`, `Cobalt 7.2`, `Cobalt 7.3+`, `ColorSource` or `Hog 4`. Decides which message templates you are offered. Messages already assigned are not changed. |
| OSC IP Address | Address of the console. Press Enter to apply it. If Eos Nomad runs on the same computer, use the address shown in the Nomad network settings. |
| OSC Protocol | `UDP`, `TCP 1.0` (packet-length framing, the default) or `TCP 1.1` (SLIP framing). Must match the console. |
| OSC TCP Port | Shown for TCP. Default 3032. |
| OSC UDP Tx Port | Shown for UDP. The port the console **receives** on. Default 8001. |
| OSC UDP Rx Port | Shown for UDP. The port the console **sends** to. Default 8000. |

### Finding the right ports

After you click a console in the list, the tool sends it a ping, which changes nothing at the console, and lists the connections that answer:

1. **TCP:** the port in the settings, 3032, 3037 and 3038, with OSC 1.0 and 1.1.
2. **UDP:** the ports in the settings, 8000 and 8001, in both directions. So it also works if RX and TX are swapped at the console.

The first one that works is used, so TCP comes before UDP. Click another one to use it instead. If nothing answers, protocol and ports stay as they are.

UDP can only be checked if **OSC TX** is on and the console's *OSC UDP TX IP Address* is this computer, because the console sends its answer there.

Console-side settings are in [Console setup](console-setup.md).

### Using the computer's own sound output (Windows)

To analyse what the computer is playing, enable its *Stereo Mix* recording device, if the sound driver provides one:

1. Right-click the speaker icon in the taskbar and open the recording devices.
2. Right-click an empty part of the list and choose **Show Disabled Devices**.
3. Right-click **Stereo Mix** and enable it.
4. Select it under [Audio input](#audio-input) in Sound2Light.

### Test signals

The last two entries under [Audio input](#audio-input) are generated inside the tool, so you can try out triggers and tempo without playing music. You don't hear them. They trigger messages like real audio, so switch the output off if the console should not react.

| Input | Contents |
|---|---|
| Test: Metronome 120 BPM | A short click on every beat, higher on the first of four |
| Test: Music 128 BPM | 18 bars that repeat, about 34 seconds. A kick drum plays on every beat (Bass). After every four bars one more joins in: chords (Low Mid), melody (High Mid), hi-hat (High). The last two bars are silent (Silence). |

With the default trigger settings, each part of the music adds one trigger. For the tempo, turn on **Auto BPM**, choose a range that contains the tempo, and wait about ten seconds.

A test signal is not remembered. The next start uses your last audio device again.

## Setting the audio level

- **Auto Gain** (on by default) adjusts the gain so that the loudest recent peak sits at about 90 % of the scale. It works between 0.5x and 5x and holds steady when the input is very quiet, so it does not amplify silence.
- After a loud passage, Auto Gain needs several seconds to raise the gain again.
- **Gain** sets the level by hand. It is available only while Auto Gain is off.
- **Compressor** lifts quiet parts relative to loud ones. 1.0 has no effect. Higher values flatten the difference.
- **Convert to dB** uses a decibel scale covering 60 dB, which makes quiet detail easier to see.

Set these before you adjust thresholds, because they change the level that every trigger sees.

## Triggers

### Controls

| Control | Range | Effect |
|---|---|---|
| Slider | 0–100 % | The threshold. The bar beside it shows the live level. |
| Frequency | 20–22050 Hz | Centre of the band (bands only) |
| Width [Oct.] | 0.3–10 | Width of the band in octaves (bands only) |
| On Delay | 0–20 s | The level must stay above the threshold this long before *On* is sent |
| Off Delay | 0–20 s | The level must stay below the threshold this long before *Off* is sent |
| Max on time | Off, or up to 20 s | The longest time the trigger stays on. *Off* is then sent even if the sound continues, and the trigger fires again only after the level has dropped below the threshold and risen again. |
| Sends | | What the trigger sends, and the mode: *Switch* or *Level*. Click to [choose](#assigning-osc-messages). Shows *Not assigned* if nothing is sent. |
| Test | | Sends *On* (or the maximum level) while you hold it, and *Off* (or the minimum level) when you release it |
| Mute | | Stops this trigger's messages. If the trigger is on, its *Off* message is sent first. A level goes back to its minimum. Speaker with a green outline: messages are sent. Crossed-out speaker with an orange outline: muted. A muted trigger does not light up, but its level is still shown. |

Frequency, width and times are hidden until you click **Show all values**. The tool remembers this. **Mute all** mutes the six triggers together, but not the tempo.

The delays and Max on time do not affect continuous *Level* messages, which are sent as the sound changes.

### Changing numbers

| Input | What happens |
|---|---|
| Click | Edits the number. Type a value and press **Enter**, or click something else, to apply it. **Escape** keeps the old value. |
| Up and down arrow keys, **−** and **+**, or the mouse wheel | Change the number in steps while you edit it. The wheel does nothing before you click, so scrolling can't change a value by accident. |
| Double click | Sets frequency, width and times to the [default](#defaults) |
| Touch, or hold the mouse button | Opens a keypad |

The ports of the console can only be typed, because each change interrupts the connection.

### Defaults

| Trigger | Frequency | Width | Threshold | On Delay | Off Delay |
|---|---|---|---|---|---|
| Bass | 80 Hz | 1 oct. | 50 % | 0 s | 0 s |
| LoMid | 400 Hz | 1 oct. | 50 % | 0 s | 0 s |
| HiMid | 1000 Hz | 1 oct. | 50 % | 0 s | 0 s |
| High | 5000 Hz | 1 oct. | 50 % | 0 s | 0 s |
| Level | | | 10 % | 0.5 s | 2 s |
| Silence | | | 90 % | 2.5 s | 1 s |

### Adjusting bands in the spectrum

- Drag the **top edge** of a band to change frequency and threshold together.
- Drag the **body** to change frequency only.
- Drag the **handles** at the left and right to change the width. The frequency stays the same.
- On a touchscreen, pinch sideways to change the width, or vertically to change the threshold.

While you drag, the values of the band are shown. If bands overlap, the one you used last is on top.

### Lowest band wins

Only one band is active at a time. Priority runs from left to right: Bass, LoMid, HiMid, High. This order is fixed, even if you move a band to another frequency. Level and Silence are not affected.

### Starting points

| Goal | Try |
|---|---|
| Flash on the kick drum | Bass band around 60–80 Hz, a short Max on time, *Switch* mode |
| Light follows the vocals | HiMid band, *Level* mode on a submaster |
| Fall back to a static look when music stops | Silence trigger that fires a cue |
| Stop flicker on sustained sound | Raise Off Delay |

## Assigning OSC messages

1. Click the button in the **Sends** row under the trigger. A window opens beside it.
2. Choose a message type at the top left. The list depends on the Console Type.
3. Fill in the target number and options.
4. Hold **Test** to try what you entered. Pressing sends *On* (or the maximum level). Releasing sends *Off* (or the minimum level).
5. Click **Apply**. Until then the trigger keeps sending its old message, and the window shows *Not applied yet*.

The window stays open, and you can use the main window at the same time. Click the **Sends** button of another trigger to switch to it. The window moves along, unless you have moved it yourself.

If there are changes you did not apply, the window asks before it switches or closes: **Apply** them, **Discard** them, or **Keep editing**. **Escape** closes the window, or goes back to editing if it is asking.

If the trigger is on when you apply another message, its old target is switched off first. The new one is used the next time the trigger switches on. A new level starts at once.

If the message changes in another way, such as by Undo or loading a preset, the window shows the new one, but it never replaces what you are entering.

Messages that do not fit any type of the current console type are shown as **Custom**.

Many types offer two modes:

- **Switch** sends an *On Value* and an *Off Value* as the trigger changes state.
- **Level** sends a continuous value. The threshold acts as full scale: a level at or above it sends the maximum. Lower the threshold to reach full sooner.

Available types:

| Console | Types |
|---|---|
| Eos | Channel, Group, Macro, Submaster, Bump Sub, Cue, Fader |
| Cobalt 7.3+ | Master, Direct Select, GOTO, BeatBoss Tap |
| Cobalt 7.2 | Master |
| ColorSource | Playback, Playback Bump |
| Hog 4 | Fader, Cue List, Scene, Macro |
| All | Custom, Inactive |

### Custom messages

| Field | Format | Example |
|---|---|---|
| On Message | `/path=argument` | `/eos/chan/1=100` |
| Off Message | `/path=argument` | `/eos/chan/1=0` |
| Level Message | `/path=` (the value is added after `=`) | `/eos/sub/1=` |
| Level Min Value | Value sent at silence | `0` |
| Level Max Value | Value sent at the threshold | `1` for an Eos submaster, `100` for a channel |

Separate several arguments with commas. Leave a field empty to send nothing. Exact syntax and typing rules are in the [OSC reference](osc-reference.md#message-syntax).

## BPM

### Three ways to set the tempo

| Method | How | Number colour |
|---|---|---|
| Automatic | Tick **Auto BPM** | Light grey. Dark grey if no tempo has been found for more than 5 seconds. |
| Tap | Click the BPM number, or press **Return**, in time with the music | Orange-red |
| Typed | Click the pencil and enter a value up to 300 | Orange-red |

Tapping or typing turns **Auto BPM** off. To go back to automatic detection, tick **Auto BPM** again.

The tapped tempo is averaged over your last three taps. A pause longer than 2 seconds starts a new measurement.

Automatic detection needs about five seconds of audio before it can give a first result. It sends the tempo repeatedly while it has a confident result. A tapped or typed tempo is sent once each time you change it.

### Range

People and algorithms often disagree on whether a song is, say, 70 or 140 BPM. The range settles it: tempos outside are doubled or halved until they fit.

| Option | Tempo range |
|---|---|
| Auto | 50–299 |
| Low | 50–99 |
| Medium (default) | 75–149 |
| High | 100–199 |
| Ultra | 150–299 |

The range applies to detected and tapped tempos.

### Sending the tempo to the console

1. Click **BPM Target**.
2. Click **Add** for each effect you want to control.
3. Enter the effect number. Each effect can be used once.
4. Choose a **Beat Multiplier** from 1/32 to 32. For example, 2 runs a chase at double speed.
5. Click **OK**.

BPM Target supports Eos and Cobalt. On Cobalt 7.3+ a target can be an effect or a BeatBoss. ColorSource and Hog 4 are not supported.

> **Eos:** the console language must be set to English, because the tempo is entered through a command-line instruction.

> **Cobalt:** when an effect is assigned to a BeatBoss, its rate becomes a multiplier of the BeatBoss tempo. Send the tempo to one or the other, not both.

The button below BPM Target mutes the tempo output.

### Effect Sync

BPM Target sends only the speed, so an effect can run at the right speed and still be off the beat. **Effect Sync** also keeps effects of an Eos console on the beat.

With **Auto BPM**, there is nothing to press: the tool finds the beat in the music, starts the effects on it and keeps them there. **Resync** is only needed if they begin on the wrong beat of a bar.

#### Set it up

1. Click **Sync Effects...** below the tempo, or choose **Effect Sync** in the **Tempo** menu. Once there is an effect, this button is **Resync**, and the pencil beside it opens the window.
2. Click **Add Effect** and enter its number. **From BPM Target** adds the effects that already get the tempo.
3. Choose its **Effect speed**. For a chase with one light on each beat, choose the number of lights, for example **1/8** for 8 lights.
4. Choose how it is **Started by**, and enter the submaster or the channels. The effect has to be switched off and on to begin on a beat.
5. Tick **Auto BPM** in the main window and play music. When the line at the top says **On the beat of the music**, the effects run.

These settings belong to the selected effect:

| Setting | Meaning |
|---|---|
| Effect | Number of the effect at the console |
| Effect speed | Part of the tempo, normally slower. At 120 BPM, **1/4** runs the effect at 30 BPM, which is one cycle for each bar in 4/4 time. The most common ones come first. The window shows the resulting speed. |
| Started by | **Submaster** is the most precise: record the effect to a submaster and use it only there. **Channels** takes the channels over from their cue. **Own messages** can be two cues, for example. For an effect that runs in a cue, choose **A cue (adjusted by eye)**. |
| Adjust by eye | **Earlier** and **Later** move the effect by 1/16 of a beat. The tool can't know where an effect in a cue is, so line it up with these two buttons. |

These apply to all effects:

| Setting | Meaning |
|---|---|
| Sync automatically while Auto BPM is on | Finds the beat in the music. Without it, only **Resync** says where the beat is. |
| Correct drift | Eos doesn't keep every speed exactly. In a test with ETCnomad, an effect at 31.5 BPM was about 60 ms late after 50 seconds, while 60 and 120 BPM stayed exact. So the effects are started again every 2 minutes, at the moment when their cycle begins. They are off for a few hundredths of a second then. Choose **Never restart the effects** if you can see that. Effects in a cue are not restarted. |
| Send earlier by | Makes up for the delay of the audio input, the console, the network and the lights. 27 ms was measured from the message to the output of ETCnomad on the same computer. Increase it if all effects are late. |

#### With Auto BPM

- **The beat** is known a few seconds after the tempo. The effects start then, and again by themselves after another song, after the output was off or after the connection was lost.
- **During the music**, small differences are made up for by running slightly faster or slower for a moment, without a visible jump. In a break without a beat, the effects go on at the same tempo.
- **The first beat of a bar** can't be found by the tool. If a chase begins on the wrong beat, click **Resync** or press **R** on the first beat. You don't have to be exact, because the tool uses the beat of the music that is closest to your click. If the effects are exactly between the beats, a click on the beat moves them too.
- **Stop Sync** stops until you click **Resync**, or switch **Auto BPM** off and on.

#### Without Auto BPM

Click **Resync**, or press **R**, on the first beat of a bar. If there is no tempo yet, keep clicking in time with the music: the clicks set the tempo as well. Click again whenever the effects are off the beat. A tapped tempo also moves the effects to the taps, without changing which beat is the first.

#### Good to know

- **Resync** always begins the effects again, with their first light. They are off for a few hundredths of a second, start at once and catch up with the beat. Effects with a cycle of one beat or less start on the next beat.
- An effect that runs in a cue can't begin again. **Resync** doesn't move it to its first light, so use **Adjust by eye**, or start it by a submaster or channels.
- An effect that starts by itself waits for a first beat. With more than four beats for a cycle it starts at once and catches up.
- Eos ignores the decimals of a tempo, so for 31.5 BPM the tool sends 31 and 32 in turn.
- A BPM target for the same effect is not sent while Effect Sync follows the beat.
- The effects stop following when you switch the output off, lose the connection or click **Stop Sync**. They keep running at the console.

### Tap button at the console

A button at an Eos console can do the same as **Resync** and the tap field, also without any effect in Effect Sync. To set it up, choose **Tap Button at the Console** in the **Tempo** menu:

1. At the console, record an empty macro with a number that is not used yet, for example 101. It needs no content, because Eos reports each macro that is fired.
2. In the tool, enter the number as **Macro**.
3. In the console's **Setup > System > Show Control > OSC**, switch **OSC TX** on. The tool must be connected, and **OSC Input** must be ticked in the tool.
4. Put the macro on a button, for example a direct select, and press it. The window shows when the last press was received.

How it works:

- **One press** is a resync: this is the first beat of a bar, and the tempo stays the same. **Auto BPM** stays on.
- **Several presses** in time with the music also tap the tempo, and switch **Auto BPM** off. Begin on the first beat. After a pause of 2 seconds, the next press is a first beat again.
- If there is no effect in Effect Sync, the button only taps the tempo.

A press arrives late, because it goes through the button, the macro and the network. The tool subtracts the **Button delay** to find out when you really pressed. The default of 80 ms is an estimate. If the effects are late after a press, increase it. If they are early, reduce it. Set **Send earlier by** in Effect Sync first, because it applies to every start.

### Live View

**Live View** shows the waveform, the spectrum and the level in each trigger's slider. Use it to set up frequencies and thresholds.

Switch it off (check box, **View** menu, or Ctrl/Cmd + L) to use as little processing power as possible, for example during a show or on a slow computer. The graphs and levels are replaced by one field for each trigger. It shows **Enabled** or **Muted** and lights up while the trigger is active. A muted trigger does not light up, because it sends nothing. Triggers, tempo and messages work the same with and without Live View.

### Waveform and minimal mode

**Waveform** shows the last five seconds of audio. Colours represent frequency content (red low, green mid, blue high) and white lines mark detected beats and hits. The waveform keeps the analysis running even with Auto BPM off, but the detected tempo is then not sent. It is only shown with Live View.

The button with the arrows at the bottom of the BPM area shrinks the window to the BPM controls only. Click it again to restore the window.

## Presets

Click the preset name at the top left. The window can stay open while you use the main window. The **File** menu also opens and saves presets.

| Control | Action |
|---|---|
| Name in the list | Loads the preset. The loaded one is outlined green, or blue if it has unsaved changes. |
| Rename | Changes the name. If it is the loaded preset, unsaved changes stay. |
| Duplicate | Copies the preset as it was saved last |
| Bin icon | Moves the preset to the Trash (Recycle Bin on Windows). Deleting the loaded preset does not change the triggers. |
| Save | Saves to the loaded preset |
| Save as | Saves as a new preset. It never replaces another one, but **File > Save As** can. |
| Open | Loads a preset from any folder |
| Reset | Restores the defaults, except the console type |

Loading does not ask about unsaved changes. Click **Undo** to get them back, as long as Sound2Light is running. Undo does not bring back a deleted preset: take it out of the Trash.

**Saved in a preset:** gain, compressor, Auto Gain, dB conversion, Lowest band wins, console type, all trigger settings and messages, mute states, BPM range, targets, manual tempo, Auto BPM and waveform display.

**Not saved in a preset:** IP address, ports, protocol, audio input, output on or off, OSC Input, OSC Monitor filters, Live View, Show view, Show all values, Graphics, window size and divider. These belong to the computer and are remembered separately.

The current state is saved a few seconds after each change and when the tool closes, and restored the next time it starts, even if you did not save a preset.

Keep presets in the default folder if you want them to appear in the list or be loaded over OSC. Avoid purely numeric names, and dots if you name files yourself: see [known issues](troubleshooting.md#known-issues).

## OSC Monitor

Lists the last 1000 messages with their time and where they come from. This is the quickest way to see what the tool is sending, or what a console's remote command looks like when it arrives. The window can stay open while you work in the main window.

| Control | Effect |
|---|---|
| Incoming Messages, Outgoing Messages | What is recorded. Incoming messages are blue. |
| Fold Level Messages | Shows the fast level messages of a trigger as one line with the latest value and the number of messages, such as `140x`. The time is that of the first one. A new line begins after 10 seconds, or after a break of 2 seconds. Untick it to see each message. |
| All messages | Shows only one trigger, or **Tempo**, **Test** (the Test buttons), **Feedback** (sent to remote controls) or **Received**. |
| Search messages | Shows only messages that contain all of the words. The value of folded and other level messages is not searched. |
| Pause | Stops the list so that you can read it. Messages are still recorded, and the button shows how many are new. Closing the window ends the pause. |
| Clear | Deletes all recorded messages, also the ones that are hidden by a filter. |
| Copy, Save | Copies what is shown, or saves it as a text file. |

The list follows new messages. Scroll up to read older ones, and it stays there.

## Shortcuts and gestures

| Input | Action |
|---|---|
| Return | Tap tempo |
| R | Resync the effects, if there are any in Effect Sync |
| Escape | Close a window, or stop editing a number without applying it |
| Ctrl/Cmd + B | Turn **Auto BPM** on or off |
| Ctrl/Cmd + Z | Undo |
| Ctrl + Y (Windows), Ctrl/Cmd + Shift + Z (Linux, Mac) | Redo |
| Ctrl/Cmd + L | Turn **Live View** on or off |
| Ctrl/Cmd + Shift + L | Switch between the **Show view** and the settings |
| Ctrl/Cmd + O | Open a preset |
| Ctrl/Cmd + S | Save the preset |
| Ctrl/Cmd + Shift + S | Save the preset as a new file |
| Cmd + , (Mac) | Settings |
| F1, or Cmd + ? on a Mac | User guide |
| Alt + F4 (Windows), Ctrl + Q (Linux), Cmd + Q (Mac) | Exit |
| Drag the side handles of a band, or Ctrl/Cmd + drag the band | Change band width |
| Two-finger pinch on a band | Change width or threshold |

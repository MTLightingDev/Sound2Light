
# Sound2Light Change Log

Versions up to 0.0.3.1.0.2 were released by ETCLabs. Later versions come from [this repository](https://github.com/MTLightingDev/Sound2Light), which continues the abandoned original.

### Next version

**New features**

- **Get Started** opens at the first start, and later from the Help menu. It has three steps: hear the music, reach the console and move a light. Each one shows if it works.

- **Bar at the top** of the window: it shows the preset, audio input and console, and has a large button to switch the output on and off. It replaces the status line and the buttons at the bottom left.

- **What each trigger sends** is always visible under its slider, with its own **Test** and **Mute** buttons. **Mute all** mutes the six triggers together.

- **Own windows for the audio input and the console** open from the bar at the top. The Settings show what is in use, with a button to change it.

- **Finding consoles:** the console window lists the Eos family consoles on your network, so you can click one instead of typing its address. A note marks addresses that may not work. It also finds the protocol and ports that work, TCP first, even if the UDP ports are swapped.

- **Undo and Redo** for triggers, messages, gain, tempo, muting, the output and loading a preset, in the bar at the top and in the new **Edit** menu (Ctrl/Cmd + Z).

- **Show view** for running a show: large tiles that light up and mute with a click, presets, a large **Tap** button and the output. Switch to it in the bar at the top. Thresholds and bands can't be moved there.

- **One window for all presets:** load with one click, save, rename, duplicate and delete. Deleted presets go to the Trash. Loading no longer asks about unsaved changes, because **Undo** brings them back.

- **Effect Sync** keeps effects of an Eos console on the beat, and not only at the right speed. With **Auto BPM**, it finds the beat in the music, starts the effects on it and corrects them from then on. Choose a part of the tempo for each effect, for example 1/8 for a chase of 8 lights with one on each beat. **Resync** chooses the first beat of a bar, also with the **R** key and by OSC.

- **Tap button at the console:** an empty Eos macro can do the same as the buttons in the tool. One press resyncs the effects, several presses also tap the tempo. The delay of the button is made up for and can be adjusted. It has its own window in the new **Tempo** menu.

- **The message window** opens beside its trigger and stays open. Click another trigger to switch to it, and use the main window at the same time, also on Windows. Changes are used when you click **Apply**, and the window asks before it closes or switches without them.

- **Numbers can be edited directly:** type them, or use the arrow keys, the mouse wheel or the − and + buttons. A double click sets the default. The keypad still opens on a touchscreen, or if you hold the mouse button.

- **Bands in the spectrum** have handles at the sides to change their width, and show their values while you drag.

- **Tooltips** explain most controls, and more controls have names for screen readers.

**Changed keys**

- **Escape** now closes a window or cancels an entry. To switch **Auto BPM** on or off, press **Ctrl/Cmd + B** instead.

**Improvements**

- **Levels** go back to their minimum when you mute a trigger, switch the output off or load a preset with another target. Before, the console kept the last level.

- **Closing the tool** switches off everything that is still on at the console.

- **OSC IP Address** is applied when you press Enter, not after each character. Incomplete addresses are refused.

- **Changes** are saved after a few seconds, so a crash or power failure no longer loses them.

- **A lost TCP connection** is shown at once. Before, the display could stay at "connected".

- **The monitor on Windows** no longer lists an empty invalid packet for each UDP message that nobody receives.

- **Assigning another message** to a trigger that is on switches the old target off at once. The new target never gets an *Off* message without an *On* message before.

- **A tapped or typed tempo** is kept when you switch on the waveform or Live View.

- **Deleting the loaded preset** no longer resets the triggers.

- **Text** that was dark grey is easier to read.

- **Show all values** (before: Show Details) and the position of the divider are remembered.

- **Without an audio input,** the app offers the test music and stays open. Before, closing the message quit the app.

- **Better OSC Monitor:** each message shows which trigger sent it. You can pause and search the list, show only one trigger, and copy or save it. Fast level messages are folded into one line.

- **About window** only shows the copyright of Sound2Light itself. The licenses of the included software are in a window of their own, which works without internet access. Test versions also show when and from what they were built.

- **Licenses** in the Help menu shows all license texts.

- **The log** starts with the full version and build number of the app.

- **Clearer names:** Decay is now **Max on time**, and Low Solo Mode is **Lowest band wins**. Presets and remote commands did not change.

### Version 1.0.5 - December 2026

**New features**

- **Live View** can be switched off (check box and **View** menu, Ctrl/Cmd + L) to hide the graphs and level indicators. Each trigger is then shown as a field that says if it is enabled and lights up while it is active, which needs very little processing power.

- **Test signals** were added to the audio inputs: a metronome and test music, to try out triggers and tempo without a sound source.

- **Graphics setting** (Windows) lets you choose between Direct3D and OpenGL in the Settings.

**Improvements**

- **Mute buttons** now show a speaker, which is crossed out when muted, instead of the confusing play and pause icons.

- **Muted triggers** no longer light up, neither in the spectrum nor in their column.

**Performance**

- **Graphs** are now drawn by the graphics card and updated together with the level indicators 30 times a second, which puts much less load on the computer.

- **Direct3D** (Windows) is now used to draw the window, because some OpenGL drivers keep a processor core busy.

- **Trigger timing** is more even, because drawing takes less time.

### Version 1.0.4 - December 2026

**New features**

- **Menu bar** with a **File** menu (Open, Save, Save As, Settings, Exit) and a **Help** menu, with the usual keyboard shortcuts of Windows, macOS and Linux.

- **Diagnostic report** can be saved with **Save Diagnostic Report** in the Settings. It is a text file with a log that you can attach to an issue. The log stays on your computer and is never sent.

**Improvements**

- **About window** links to [www.Sound2Light.app](https://www.sound2light.app), the GitHub repository and the licenses, and names the libraries that are used.

- **Crash reports** can now be read, because releases come with debug symbols.

**Bug fixes**

- **Saved audio input:** the tool no longer starts without audio and without a message if the saved input could not be opened.

**Licensing**

- **Copyright** of Proactive LLC was added for the changes since the fork. The copyright of ETC for the original software and the MIT license stay as they are.

### Version 1.0.0 - December 2026

First version of the independently maintained project.

**Platform**

- Moved to Qt 5.15, C++17 and CMake

- Added a signed and notarized macOS app (Apple Silicon, macOS 26 or later), which tells you about new versions

- The Windows version is distributed through the Microsoft Store

- Fixed: every start mirrored all trigger thresholds (30 % became 70 %) and showed a wrong Compressor value

- Added automated tests, which GitHub runs on macOS, Windows and Linux for each change

- Packages now include all required QML modules. Some windows could silently fail to open without them.

- Show an error message if a window can't be loaded

- Added the microphone and local network permission texts on macOS

- The macOS app ID is now `net.proactivellc.sound2light`. macOS asks for microphone and network access again, settings and presets are kept.

**OSC messages**

- Fixed the message type and other lists not being selectable in the OSC Message and BPM Target windows on macOS

- Fixed the OSC Message window showing the wrong trigger if it was still open for another one

- Fixed stored messages being replaced when the OSC Message window was opened and closed with OK

- Fixed decimal Eos group numbers being lost when reopening the window

- Fixed incoming messages that are split across several TCP packets

- Fixed decoding of incoming TCP 1.1 (SLIP) messages

- Fixed the program hanging on an incomplete OSC bundle

**Triggers and tempo**

- Send the Off message when a trigger is muted, or OSC Output is switched off, while the trigger is on

- Mute states from presets and Reset now apply to On and Off messages too

- `/s2l/bpm/enabled` and the Escape key now switch Auto BPM

- Remote mute commands ignore a 0, so a console button toggles only once per press

- Loading a preset only sends its tempo if it is a manual tempo and not muted

- Audio devices that can't deliver 16-bit samples now work, and 44.1 kHz is used whenever the device allows it

**Presets and display**

- New app icon and logo, and an About window with the credits of the original project

- Changes to BPM settings, mutes, waveform and Low Solo Mode now mark the preset as changed

- A preset is no longer replaced if saving the current one was cancelled or failed

- Reset now includes Auto BPM, the tempo mute and the manual tempo

- Fixed the receive port shown above the spectrum when using UDP

**From the original project, never released there**

- Fixed the Eos Group number range, which now accepts 0.001 to 9999.999 (March 2019)

- Fixed Hog 4 fader values, which now go up to 255 instead of 100 (August 2018)

- Fixed the Preset List dialog opening behind the main window (August 2018)

**Documentation**

- Rewrote the documentation in Markdown and removed the outdated PDF manuals and Magic Sheet example

### Version 0.0.3.1.0.2 - 24 Jul 2018

- Reenabled maximize button

- Make waveform independent from BPM detection

- Replace "BPM Detection" checkbox with "Auto BPM"

### Version 0.0.3.1.0.1 - 23 Jul 2018

- Added Hog 4 OSC commands (Fader, Cue List, Scene and Macro)

- Fix latency issue (reduced latency from >300ms to 80ms)

### Version 0.0.2.1.0.9 - 1 Mar 2017

- Supports Muting the OSC output of individual channels

### Version 0.0.2.1.0.8 - 1 Mar 2017

- Fixed BPM OSC Messages with a one digit value being interpreted falsely on EOS

- Fixed Manualy entered BPMs not being saved in presets

### Version 0.0.2.1.0.7 - 14 Sep 2016

- Fixed BPM OSC Messages not stopping when turning of OSC Output

- Fixed Manualy entered BPMs not being transmitted to the console

### Version 0.0.2.1.0.6 - 12 Sep 2016

- Added Minimal Mode that reduces the GUI to just BPM

- Added option to enter a BPM using a number keypad

### Version 0.0.2.1.0.5 - 9 Sep 2016

- Added BPM Detection for Cobalt 7.3 and 7.2

- Added tap tempo by clicking on the bpm number to overwrite automatic detection

- Moved OSC Monitor Button out of Settings onto the main GUI

### Version 0.0.2.1.0.4 - 7 Sep 2016

- Fixed Waveform not initially displaying on Windows

- Improved BPM Detection and added "Auto" range

### Version 0.0.2.1.0.3 - 6 Sep 2016

- Saved Waveform display status in presets and autosave

- Added new "Ultra" Option to BPM Ranges

- Fixed A Bug that prevented BPM Detection in very quiet signals

- Made BPM Label indicate its probably outdated value if no 
  tempo could be detected within 5 seconds by turning grey

- Improved BPM Target User Interface

### Version 0.0.2.1.0.2	- 6 Sep 2016

- fixed windows installer issues

### Version 0.0.2.1.0.1	-  2 Sep 2016

- added BPM Detection for EOS


### Version 0.0.1.1.0.16	- 22 Aug 2016

- added Low Solo Mode


### Version 0.0.1.1.0.15	- 29 Apr 2016

- added status LED for incoming messages


### Version 0.0.1.1.0.14	- 28 Apr 2016

- added predefined OSC messages for ColorSource console

- added predefined OSC messages for Cobalt v7.3+

- fixed predefined OSC messages for Cobalt v7.2

- fixed incorrect handling of incoming bundled OSC messages


### Version 0.0.1.1.0.13	- 27 Apr 2016

- renamed "Output Enabled" checkbox to "OSC Output"

- renamed "OSC Input Enabled" checkbox to "OSC Input"

- increased font size in OSC Monitor

- changed color of incoming messages in OSC Monitor

- fixed default values of checkboxes in OSC Monitor

- Renamed "Cobalt" console type to "Cobalt 7.2"


### Version 0.0.1.1.0.12	- 26 Apr 2016

- added checkbox "OSC Input Enabled" to control OSC input

- fixed a bug where the OSC Message Dialog displayed incorrect values


### Version 0.0.1.1.0.11	- 22 Apr 2016

- added Clear button to OSC Log dialog

- fixed modality of dialogs on Mac OS X

- renamed "Send OSC" checkbox to "Output enabled"

- renamed "OSC Log" dialog to "OSC Monitor"


### Version 0.0.1.1.0.10	- 21 Apr 2016

- software can now be controlled by OSC messages

	- Preset selection
	- enable or disable Trigger Output
	- optional Level Feedback

- added OSC Log Dialog

- predefined messages for Eos will now be sent as User 0

	-> won't affect the commandline anymore

- added support for Mac OS X


### Version 0.0.1.1.0.9	- 14 Apr 2016

- changed unit of Bandpass Width to Octaves

- added connection status LED right of status text

- added setting to change OSC TCP port


### Version 0.0.1.1.0.8	- 8 Apr 2016

- replaced SpinBoxes with more touchfriendly Number Pad

- changed application icon

- fixed High DPI scaling (i.e. on Microsoft Surface)


### Version 0.0.1.1.0.7	- 1 Apr 2016

- Bandpass Previews can now be manipulated with pinch gestures

- the currently loaded Preset is now highlighted in the Preset List

- fixed OSC message dialog not showing the currently used settings


### Version 0.0.1.1.0.6	- 31 Mar 2016

- bandpass width can now be changed by dragging it while holding CTRL

- added Fader message type to Eos OSC messages

- added option to send OSC over TCP instead of UDP

- added option to choose between OSC 1.0 or 1.1 packet framing

- installer now optionally creates a dekstop icon


### Version 0.0.1.1.0.5	- 29 Mar 2016

- added preset list dialog with option to remove presets

- improved default parameter settings

- added confirm-dialogs before discarding or deleting changes


### Version 0.0.1.1.0.4	- 24 Mar 2016

- added dialog to save and load presets

- added button to reset parameters to factory defaults


### Version 0.0.1.1.0.3	- 23 Mar 2016

- added Splash Screen

- added Automatic Gain Control (AGC)


### Version 0.0.1.1.0.2	- 22 Mar 2016

- improved FFT analysis (44 samples/sec, 4096 steps)

- added continuous OSC command values


### Version 0.0.1.1.0.1 	- 17 Mar 2016

- added 'About' with Version and Copyright infos

- improved trigger indication

- added dialog box for pre-define Eos Channel and Flash Button OSC messages

- added option to switch off OSC Send

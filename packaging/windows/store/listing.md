# Microsoft Store listing (English, United States)

Copy each block into the field of the same name in Partner Center. Everything describes version 1.0.5.

## Product name

```text
Sound2Light
```

## Short description

```text
Make your lights follow the music. Sound2Light listens to live audio and turns bass, mids, highs, level, silence and tempo into OSC messages for your lighting console.
```

## Description

```text
Sound2Light needs a lighting console or other software that receives OSC (Open Sound Control) over the network, and an audio input such as a microphone or line input. It does not control lights by itself.

Make your lights follow the music. Sound2Light listens to live audio, shows it as a spectrum, and sends messages to your lighting console when something happens in the sound. Flash a submaster on the kick drum, let a channel follow the vocals, run effects at the tempo of the song, or fall back to a static look when the music stops.

SIX TRIGGERS
Four frequency bands, an overall level and a silence detector each have their own threshold, delays and decay. Drag the bands directly in the spectrum. Each trigger can switch something on and off, or send a level that follows the sound.

TEMPO
The tempo is found automatically, or you can tap it or type it in. Send it to effects on Eos and Cobalt consoles, at the same speed or a multiple of it.

MESSAGES FOR YOUR CONSOLE
Choose a target such as a submaster, cue, macro or fader, enter its number and press Test. Templates are included for the ETC Eos family, Cobalt and ColorSource, and for High End Systems Hog 4. Anything else that understands OSC can be controlled with custom messages.

MADE FOR SHOWS
Save your setups as presets. Mute single triggers, or all output, at any time. Lights that a trigger switched on are switched off first. Switch off Live View to hide the graphs and save processing power. Sound2Light can itself be controlled over OSC, and the OSC Monitor shows every message that is sent or received.

TRY IT FIRST
A built-in metronome and test music let you set up triggers and tempo without a sound source.

GOOD TO KNOW
- Test the app with your own console before you use it in a show.
- Tempo output is available for Eos and Cobalt consoles.
- To analyze sound played by the same computer, you need a recording device for it, such as Stereo Mix.
- Presets are removed when you uninstall the app. Save copies in another folder if you want to keep them.

Sound2Light is free and open source. It continues the original Sound2Light project created at ETCLabs, and is maintained independently.

This is unofficial software. It is not made, endorsed or supported by Electronic Theatre Controls (ETC) or High End Systems. Eos, Cobalt, ColorSource and Hog are names of their respective owners, used only to describe compatibility.
```

## What's new in this version

Leave empty for the first submission. For an update from version 1.0.4:

```text
- Uses much less processing power: the graphics card now draws the spectrum and the waveform
- Live View can be switched off to hide the graphs and save even more power during a show
- A metronome and test music as audio inputs, to try out triggers and tempo without a sound source
- The window is now drawn with Direct3D. You can switch to OpenGL with Graphics in the Settings.
- The mute buttons show a speaker, and muted triggers no longer light up
```

## Product features

One line for each field:

```text
Live spectrum with four adjustable frequency bands
Separate triggers for overall level and silence
Threshold, on delay, off delay and maximum on time for each trigger
Automatic tempo detection, tap tempo and manual entry
Message templates for Eos, Cobalt, ColorSource and Hog 4
Custom OSC messages for other consoles and software
OSC over UDP and TCP (OSC 1.0 and 1.1)
Presets, and a mute button for each trigger
Remote control over OSC
OSC Monitor for sent and received messages
Metronome and test music to try it without a sound source
Live View can be switched off to save processing power
```

## Screenshots

Upload the files from `screenshots/` under **Desktop**, in this order.

| File | Caption |
|---|---|
| `1-main-window.png` | See the sound as a spectrum. Bands light up when they are triggered. |
| `2-osc-message.png` | Choose what a trigger controls, and test it right away. |
| `3-bpm-targets.png` | Send the tempo of the music to the effects of your console. |
| `4-osc-monitor.png` | Watch every message that is sent and received. |
| `5-details.png` | Fine-tune frequency, width, delays and decay of each trigger. |

## Store logos

| Field | File |
|---|---|
| 1:1 App tile icon (300 x 300) | `logos/app-tile-300x300.png` |
| 2:3 Poster art (1440 x 2160), optional | `logos/poster-1440x2160.png` |
| 1:1 Box art (2160 x 2160), optional | `logos/box-art-2160x2160.png` |
| 16:9 Super hero art (3840 x 2160), optional | `logos/hero-3840x2160.png` |

## Search terms

At most seven. Names of other products are not allowed here.

```text
sound to light
OSC
lighting console
stage lighting
beat detection
BPM
audio trigger
```

## Copyright and trademark info

```text
Copyright (c) 2016 Electronic Theatre Controls, Inc. Copyright (c) 2025 Proactive LLC. Developed by MTLightingDev.
```

## Additional license terms

```text
Sound2Light is open source software under the MIT license. The full text, and the licenses of the included libraries (Qt, LGPL version 3, FFTReal and EosSyncKit), are included with the app under Help > Licenses.
```

## Additional system requirements

| | Minimum | Recommended |
|---|---|---|
| 1 | A microphone or other audio input | An audio interface with a line input at 44.1 kHz |
| 2 | A lighting console or software that receives OSC, reachable over the network | A wired network connection to the console |

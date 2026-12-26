# Privacy policy

Applies to the Sound2Light app from [this repository](https://github.com/MTLightingDev/Sound2Light), including the version in the Microsoft Store. Last changed: December 25, 2026.

**Sound2Light does not collect any data about you, and sends nothing to its developers.** It has no accounts, advertising, analytics or crash reporting.

## Audio

The app listens to the audio input you select, for example a microphone or a line input. The sound is analysed in memory while the app runs. It is never recorded, saved or sent to anyone. Only the results, such as "the bass is loud" or "120 BPM", are used to create control messages.

## Network

The app sends control messages (OSC) to the one address you enter in the settings, normally a lighting console in your own network. It also receives such messages, so that other devices can control it. These messages are not encrypted. They contain levels, tempo, preset names and the commands you set up, but no audio.

### Updates (macOS)

The macOS version looks for a new version about once a day. For this it downloads a list from our file storage, which is hosted by Linode (Akamai). If you choose to update, it downloads the new version from there. As with any download, the server sees your IP address and the version of the app. No other information is sent. To check only when you choose *Check for Updates*, run this in Terminal:

```bash
defaults write net.proactivellc.sound2light SUEnableAutomaticChecks -bool false
```

The Windows version from the Microsoft Store is updated by the Store and does not do this.

### Everything else

The app connects to nothing else.

The project website and the pages on GitHub only open, in your browser, if you click a link in the Help menu or the About window. As with any website, their servers then see your IP address. GitHub has its own [privacy statement](https://docs.github.com/en/site-policy/privacy-policies/github-general-privacy-statement).

## Files

Settings and presets are stored only on your computer: the console address and ports, the name of the audio input, the window size and your triggers. The list in the OSC Monitor is kept in memory and is gone when you close the app. You can delete the files at any time, see [Files and preset format](file-formats.md).

If you install from the Microsoft Store, Microsoft handles your account and the download. The [Microsoft privacy statement](https://privacy.microsoft.com/privacystatement) applies to that, including any usage and crash statistics that Windows may collect and show to app developers.

## Questions

Please open an [issue](https://github.com/MTLightingDev/Sound2Light/issues). Issues are public, so don't include personal information.

Changes to this policy are published on this page. Its history shows what changed.

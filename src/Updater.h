#ifndef UPDATER_H
#define UPDATER_H

// Automatic updates with Sparkle. Only part of the macOS releases (CMake option ENABLE_UPDATES), so that
// a release can't replace a copy that is being developed. The Microsoft Store updates the Windows version.

// Starts the daily check and adds "Check for Updates..." to the application menu.
// Call it once, after the main window was loaded.
void startUpdater();

#endif // UPDATER_H

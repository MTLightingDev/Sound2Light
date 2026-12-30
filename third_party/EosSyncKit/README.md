# EosSyncKit (console search only)

Four files of [EosSyncKit](https://github.com/MTLightingDev/EosSyncKit) 1.0.0, commit `f4e7352`, MIT License.

They are unchanged, except that two `const` are removed in `discovery.cpp`: in the loop of `ownNetworks()` and at `timeval wait` in `waitToConnect()`. The Windows headers of MinGW 8.1, which comes with Qt 5.15, do not accept them.

They find Eos family consoles on the network. The rest of EosSyncKit is not needed here, and requires EosSyncLib. To update, copy the files again, change the version and commit above, and read the changelog of EosSyncKit.

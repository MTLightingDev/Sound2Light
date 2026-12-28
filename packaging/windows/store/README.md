# Publishing in the Microsoft Store

Everything for a submission to [Partner Center](https://partner.microsoft.com/dashboard). Store rules checked in December 2026 (Store Policies 7.20).

| File | Contents |
|---|---|
| [listing.md](listing.md) | All texts of the Store page, and which picture goes where |
| `screenshots/`, `logos/` | Pictures for the Store page |
| [Privacy policy](../../../doc/privacy.md) | Required, because the app uses the microphone |
| `Assets/`, `AppxManifest.xml.in`, `PackageStore.cmake` | Icons, manifest and script for the MSIX package |
| `identity.cmake` | Your values from Partner Center and the reserved app name |
| `submit.py` | Submits a new version, used by the Release workflow |
| `make.sh` | Creates all pictures again after a change of the app or the icon |

## Updates

The first version is in the Store: [Sound 2 Light](https://apps.microsoft.com/detail/9N5N133G1KKK). New versions are submitted by the [Release workflow](../../../doc/building.md#making-a-release) with `submit.py`. It sends the package, and the description, **What's new**, product features, search terms and screenshots from [listing.md](listing.md). Everything else stays as it is in Partner Center. The version goes live as soon as Microsoft approves it.

Don't change a submission in Partner Center that was created this way, and don't leave an unfinished one there: both stop the automatic submission.

### Access data, needed once

1. In Partner Center, open **Account settings > Tenants** and associate a Microsoft Entra ID, or create one for free.
2. Open **User management > Microsoft Entra applications**, add an application and give it the role **Manager**.
3. Open the application, note the tenant ID and client ID, and add a key. The key is only shown once, and it expires.
4. On GitHub, open **Settings > Environments** and create the environment `release`. Under **Deployment branches and tags**, choose **Selected branches and tags** and add `master`.
5. In this environment, add the secrets `STORE_TENANT_ID`, `STORE_CLIENT_ID` and `STORE_CLIENT_SECRET`.

Without the secrets, the workflow submits nothing. Then download `Microsoft-Store-submission-<version>` from its page and submit it by hand with the steps below.

## Before the first submission

- [ ] The [Windows build](https://github.com/MTLightingDev/Sound2Light/actions/workflows/windows.yml) is green
- [ ] The Windows app was tested by hand with live audio, best also with a console
- [ ] `VERSION_STRING` in `src/versionInfo.h` is `1.0.0` or higher. The Store doesn't accept versions that start with 0.
- [ ] You are comfortable with publishing under the name "Sound2Light". It is the name of the original ETCLabs project, and the MIT license covers its code but gives no rights to names. Ask ETC, or choose another name, if in doubt.
- [ ] The privacy policy is on `master`, so that its address works

## Steps

1. In Partner Center, create a new **MSIX or PWA app** and reserve a name. This was done: the name is `Sound 2 Light`.
2. Open **Product identity** and copy the three values into `identity.cmake`, together with the reserved name as `DISPLAY_NAME`. This was done too.

   Raise `VERSION_STRING` in `src/versionInfo.h` for every submission. The Store rejects a version that isn't higher than the last one.
3. Create the package on Windows, or push the change and download it from the Windows workflow run:

   ```bash
   cmake --build build --config Release --target package_store
   ```

   Without the values from step 2, this makes an unsigned test package with a different name. To make one now, empty the values in `identity.cmake` for that build.
4. Test the package, see below.
5. Fill in the submission with the answers below and [listing.md](listing.md), upload `Sound2Light_<version>_Store.msix` and submit it.

Microsoft signs the package. You need no certificate.

Keep the debug symbols of the submitted package, see [Making a release](../../../doc/building.md#making-a-release). If you use the package from a workflow run, take both files from the **same run**.

## Answers for the submission

### Pricing and availability

| Field | Answer |
|---|---|
| Markets | All |
| Visibility | Public. For a trial run, choose a private audience first. |
| Base price | Free |

### Properties

| Field | Answer |
|---|---|
| Category | Music |
| Secondary category | Utilities + tools |
| Does the product access, collect or transmit personal information? | Yes (it uses the microphone; the policy explains that nothing is collected) |
| Privacy policy URL | `https://github.com/MTLightingDev/Sound2Light/blob/master/doc/privacy.md` |
| Website | `https://github.com/MTLightingDev/Sound2Light` |
| Support contact | `https://github.com/MTLightingDev/Sound2Light/issues` |
| System requirements | Microphone: minimum. Keyboard and mouse: minimum. |
| Accessibility declaration | Leave unchecked, this has not been tested |

### Age ratings

Choose the category for utilities or other apps. Sound2Light has no violence, sexual content, strong language, gambling, controlled substances, purchases, user communication, shared location or unrestricted web access, so answer these questions with **No**.

### Restricted capability: runFullTrust

```text
Sound2Light is an existing Win32 desktop app, written in C++ with Qt and packaged as MSIX. It needs runFullTrust because it runs as a normal desktop process. It uses this only to read the audio input the user selects, to send and receive OSC messages over the local network, to open and save preset files the user chooses, and to write a small log file that stays on the computer. It does not need administrator rights, installs no drivers or services, and does not change system settings.
```

### Notes for certification

```text
No account and no lighting console are needed for a test. An audio input (microphone) is required.

1. Start the app. Allow microphone access if Windows asks. If Windows Firewall asks, private networks are sufficient.
2. Open File > Settings. Click Change next to Console, set OSC IP Address to 127.0.0.1 and OSC Protocol to UDP, and click OK. Click Change next to Audio Input, choose the microphone, and click OK.
3. Play music or speak near the microphone. The spectrum moves.
4. In the Bass column, click "Not assigned". Choose Submaster and click OK.
5. Make sure the button at the top right says "Output on", then click Monitor. "[Out]" lines appear while there is bass in the sound. Lower the Bass slider if necessary.

With OSC Protocol set to TCP and no console connected, the bar at the top says "not connected". This is expected.

Audio is analyzed in memory only. It is not recorded or sent.
The app contains the Qt libraries under the LGPL version 3. License texts are in the "licenses" folder of the package.
```

## Testing the package

The test package can be installed on Windows 11 in PowerShell as administrator:

```powershell
Add-AppxPackage -AllowUnsigned .\Sound2Light_<version>_StoreTest.msix
```

Check these, because Store apps differ from the ZIP version:

- [ ] The app starts, and the icon is sharp in Start and on the taskbar, in light and dark mode
- [ ] The microphone works, also after it was blocked and allowed again in the Windows privacy settings
- [ ] The app receives OSC from another computer
- [ ] Presets are still there after a restart and after installing a newer version. Windows may keep them in a private folder of the app and delete them when it is uninstalled.
- [ ] Every dialog opens

Also run the **Windows App Certification Kit** from the Windows SDK. The Store runs similar checks.

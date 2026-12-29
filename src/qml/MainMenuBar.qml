// Copyright (c) 2016 Electronic Theatre Controls, Inc., http://www.etcconnect.com
// Copyright (c) 2025 Proactive LLC
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.

import QtQuick 2.5
import QtQuick.Controls 1.4
import QtQuick.Dialogs 1.2

import "style"  // import all files in style dir
import "links.js" as Links

// ------------------ The menu bar of the main window ------------------
// "Ctrl" is the Command key on macOS. macOS also moves Settings, Quit and About to the app menu.
DarkMenuBar {
	id: root

	// true while a menu is open, its keys must not trigger other shortcuts then
	property bool menuIsOpen: false

	function openPreset() {
		if (controller.presetChangedButNotSaved) {
			unsavedChangesDialog.open()
		} else {
			controller.openLoadPresetDialog()
		}
	}

	property MessageDialog unsavedChangesDialog: MessageDialog {
		title: "Unsaved Changes"
		text: "Discard unsaved changes?"
		standardButtons: StandardButton.Cancel | StandardButton.Discard | StandardButton.Save
		modality: Qt.ApplicationModal
		onAccepted: {
			// Save Button:
			// only load another preset if the changes were really saved:
			if (controller.saveCurrentPreset()) controller.openLoadPresetDialog()
		}
		onDiscard: controller.openLoadPresetDialog()
	}

	Menu {
		title: "&File"
		onAboutToShow: root.menuIsOpen = true
		onAboutToHide: root.menuIsOpen = false

		MenuItem {
			text: "&Open..."
			shortcut: StandardKey.Open
			onTriggered: root.openPreset()
		}
		MenuSeparator {}
		MenuItem {
			text: "&Save"
			shortcut: StandardKey.Save
			onTriggered: controller.saveCurrentPreset()
		}
		MenuItem {
			text: "Save &As..."
			shortcut: "Ctrl+Shift+S"  // StandardKey.SaveAs is empty on Windows
			onTriggered: controller.openSavePresetAsDialog()
		}
		MenuSeparator {}
		MenuItem {
			text: "Se&ttings..."
			shortcut: StandardKey.Preferences
			onTriggered: controller.openDialog("qrc:/qml/SettingsDialog.qml")
		}
		MenuSeparator {}
		MenuItem {
			text: Qt.platform.os === "windows" ? "E&xit" : "&Quit"
			shortcut: StandardKey.Quit  // empty on Windows, where the system handles Alt+F4
			onTriggered: Qt.quit()
		}
	}

	Menu {
		title: "&Edit"
		onAboutToShow: root.menuIsOpen = true
		onAboutToHide: root.menuIsOpen = false

		MenuItem {
			text: "&Undo" + (controller.undoName ? " " + controller.undoName : "")
			shortcut: StandardKey.Undo
			enabled: controller.canUndo
			onTriggered: controller.undo()
		}
		MenuItem {
			text: "&Redo" + (controller.redoName ? " " + controller.redoName : "")
			shortcut: Qt.platform.os === "windows" ? "Ctrl+Y" : "Ctrl+Shift+Z"
			enabled: controller.canRedo
			onTriggered: controller.redo()
		}
	}

	Menu {
		title: "&View"
		onAboutToShow: root.menuIsOpen = true
		onAboutToHide: root.menuIsOpen = false

		MenuItem {
			id: liveViewItem
			text: "&Live View"
			shortcut: "Ctrl+L"
			checkable: true
			checked: controller.liveView
			onTriggered: controller.liveView = checked
		}
	}

	// the item changes "checked" itself, so a binding would be lost:
	property Connections liveViewConnection: Connections {
		target: controller
		function onLiveViewChanged() { liveViewItem.checked = controller.liveView }
	}

	Menu {
		title: "&Help"
		onAboutToShow: root.menuIsOpen = true
		onAboutToHide: root.menuIsOpen = false

		MenuItem {
			text: "&User Guide"
			shortcut: StandardKey.HelpContents
			onTriggered: Qt.openUrlExternally(Links.USER_GUIDE)
		}
		MenuItem {
			text: "&Troubleshooting"
			onTriggered: Qt.openUrlExternally(Links.TROUBLESHOOTING)
		}
		MenuItem {
			text: "&Report a Problem..."
			onTriggered: Qt.openUrlExternally(Links.REPORT_PROBLEM)
		}
		MenuSeparator {}
		MenuItem {
			text: "Sound2Light &Website"
			onTriggered: Qt.openUrlExternally(Links.WEBSITE)
		}
		MenuItem {
			text: "&GitHub Repository"
			onTriggered: Qt.openUrlExternally(Links.REPOSITORY)
		}
		MenuSeparator {}
		MenuItem {
			text: "&About Sound2Light"
			onTriggered: controller.openDialog("qrc:/qml/AboutDialog.qml")
		}
	}
}

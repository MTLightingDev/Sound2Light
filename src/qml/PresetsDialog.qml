// Copyright (c) 2016 Electronic Theatre Controls, Inc., http://www.etcconnect.com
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
import QtQuick.Window 2.2
import Qt.labs.folderlistmodel 2.1

import "style"  // import all files in style dir

// --------------------- A window to load, save and manage presets -------------
// It stays open, and the main window can be used meanwhile. Loading doesn't ask about unsaved changes, because it can be
// undone. Questions and names are entered in a bar at the bottom.
Window {
	id: root
	title: "Presets"
	// a tool window stays in front of the main window, but not in front of other apps:
	flags: Qt.Tool | Qt.WindowTitleHint | Qt.WindowSystemMenuHint | Qt.WindowCloseButtonHint
	width: 440
	height: 420
	minimumWidth: 380
	minimumHeight: 300

	readonly property string trash: Qt.platform.os === "windows" ? "Recycle Bin" : "Trash"

	// what the bar at the bottom asks: "saveAs", "rename", "delete", "reset", or "" if it is hidden
	property string task
	property string taskFile  // the preset it is about
	property string taskName
	property string error

	// called by MainController::openDialog()
	function open() {
		show()
		raise()
		requestActivate()
	}

	// called by MainController::openDialog() if this window is already open
	function request(target) {
		raise()
		requestActivate()
	}

	function load(file) {
		error = ""
		controller.loadPreset(file)
		if (!controller.isLoadedPreset(file)) error = "This file could not be loaded"
	}

	function ask(newTask, file, name) {
		error = ""
		taskFile = file
		taskName = name
		task = newTask
		if (nameField.visible) {
			nameField.text = name
			nameField.selectAll()
			nameField.forceActiveFocus()
		}
	}

	function cancel() {
		error = ""
		task = ""
		content.forceActiveFocus()
	}

	function confirm() {
		var result = ""
		if (task === "saveAs") result = controller.saveNewPreset(nameField.text)
		else if (task === "rename") result = controller.renamePreset(taskFile, nameField.text)
		else if (task === "delete") result = controller.deletePreset(taskFile)
		else if (task === "reset") controller.resetPreset()
		if (result) error = result  // the bar stays open to try again
		else cancel()
	}

	function save() {
		error = ""
		if (!controller.presetName) ask("saveAs", "", "")
		else if (!controller.saveCurrentPreset()) error = "The preset could not be saved"
	}

	function finish() {
		visible = false
		controller.dialogIsClosed(root)
	}

	onClosing: controller.dialogIsClosed(root)

	Action {
		shortcut: "Escape"
		onTriggered: root.task ? root.cancel() : root.finish()
	}

	FolderListModel {
		id: presetsModel
		folder: "file:" + controller.getPresetDirectory()
		nameFilters: ["*.s2l"]
		showDirs: false
		sortField: FolderListModel.Name
	}

	Item {
		id: content
		anchors.fill: parent

		DarkBlueStripedBackground {}

		// ------------------------------- Loaded Preset ------------------------------
		Rectangle {
			id: header
			width: parent.width
			height: 34
			color: "#333"
			GreyText {
				objectName: "loadedPreset"
				x: 20
				width: parent.width - 40 - (editedText.visible ? editedText.width + 10 : 0)
				height: parent.height
				verticalAlignment: Text.AlignVCenter
				elide: Text.ElideRight
				textFormat: Text.PlainText
				text: controller.presetName || "No preset"
				font.pointSize: 12
				color: "#e4e6e9"
			}
			GreyText {
				id: editedText
				anchors.right: parent.right
				anchors.rightMargin: 20
				height: parent.height
				verticalAlignment: Text.AlignVCenter
				visible: controller.presetChangedButNotSaved
				text: "Edited"
				color: "#ffa060"
			}
		}

		// ------------------------------- List ------------------------------
		ScrollView {
			id: listArea
			anchors.top: header.bottom
			anchors.bottom: buttons.top
			anchors.margins: 10
			x: 10
			width: parent.width - 20
			enabled: !root.task
			opacity: enabled ? 1 : 0.4
			ListView {
				id: presetList
				objectName: "presetList"
				model: presetsModel
				clip: true
				delegate: Row {
					id: row
					objectName: "preset " + fileBaseName
					// a preset with this name can be created with the file dialog, but it would look like the internal file:
					readonly property bool hidden: fileBaseName === "autosave"
					width: ListView.view.width
					height: hidden ? 0 : 34
					visible: !hidden
					DarkButton {
						id: loadButton
						width: parent.width - 176
						height: parent.height
						text: fileBaseName
						tooltip: "Load " + fileBaseName
						fontPointSize: 11
						highlightColor: controller.presetChangedButNotSaved ? "lightblue" : "lightgreen"
						onClicked: root.load(filePath)
						function update() { highlighted = controller.isLoadedPreset(filePath) }
						Component.onCompleted: update()
						Connections {
							target: controller
							function onPresetNameChanged() { loadButton.update() }
						}
					}
					DarkButton {
						width: 66
						height: parent.height
						text: "Rename"
						Accessible.name: "Rename " + fileBaseName
						onClicked: root.ask("rename", filePath, fileBaseName)
					}
					DarkButton {
						width: 76
						height: parent.height
						text: "Duplicate"
						tooltip: "Copy this preset as it was saved"
						Accessible.name: "Duplicate " + fileBaseName
						onClicked: root.error = controller.duplicatePreset(filePath)
					}
					DarkButton {
						width: 34
						height: parent.height
						tooltip: "Move this preset to the " + root.trash
						Accessible.name: "Delete " + fileBaseName
						onClicked: root.ask("delete", filePath, fileBaseName)
						Image {
							anchors.fill: parent
							anchors.margins: 9
							fillMode: Image.PreserveAspectFit
							source: "qrc:/images/trash_icon.png"
							opacity: 0.5
						}
					}
				}
			}
		}
		CenterLabel {
			anchors.centerIn: listArea
			text: "No presets yet"
			visible: presetsModel.count === 0
		}

		// --------------------- Save, Save As, Open, Reset and Close -----------------
		Row {
			id: buttons
			anchors.bottom: parent.bottom
			anchors.bottomMargin: 10
			x: 10
			width: parent.width - 20
			height: 34
			visible: !root.task
			DarkButton {
				width: parent.width / 5
				height: parent.height
				text: "Save"
				tooltip: "Save the changes to the loaded preset"
				onClicked: root.save()
			}
			DarkButton {
				width: parent.width / 5
				height: parent.height
				text: "Save as..."
				tooltip: "Save as a new preset"
				onClicked: root.ask("saveAs", "", controller.presetName)
			}
			DarkButton {
				width: parent.width / 5
				height: parent.height
				text: "Open..."
				tooltip: "Load a preset from any folder"
				onClicked: { root.error = ""; controller.openLoadPresetDialog() }
			}
			DarkButton {
				width: parent.width / 5
				height: parent.height
				text: "Reset..."
				tooltip: "Set everything to its default"
				onClicked: root.ask("reset", "", "")
			}
			DarkButton {
				width: parent.width / 5
				height: parent.height
				text: "Close"
				onClicked: root.finish()
			}
		}

		// --------------------- Error without a question -----------------
		Rectangle {
			anchors.bottom: buttons.top
			anchors.bottomMargin: 6
			x: 10
			width: parent.width - 20
			height: 30
			visible: !root.task && root.error
			color: "#333"
			border.color: "#ffa060"
			CenterLabel {
				anchors.fill: parent
				text: root.error
			}
		}

		// --------------------- Name or Question -----------------
		Rectangle {
			objectName: "taskBar"
			anchors.bottom: parent.bottom
			width: parent.width
			height: nameField.visible ? 124 : 90
			visible: root.task
			color: "#333"
			border.color: "#ffa060"
			GreyText {
				objectName: "taskText"
				x: 10
				width: parent.width - 20
				height: 44
				horizontalAlignment: Text.AlignHCenter
				verticalAlignment: Text.AlignVCenter
				wrapMode: Text.Wrap
				elide: Text.ElideRight
				textFormat: Text.PlainText
				color: root.error ? "#ffa060" : "#e4e6e9"
				text: {
					if (root.error) return root.error
					switch (root.task) {
					case "saveAs": return "Name of the new preset:"
					case "rename": return "New name for \"" + root.taskName + "\":"
					case "delete": return "Move \"" + root.taskName + "\" to the " + root.trash + "?"
							+ (controller.isLoadedPreset(root.taskFile) ? "\nThe triggers stay as they are now." : "")
					case "reset": return "Set everything except the console type to its default?"
					}
					return ""
				}
			}
			DarkTextField {
				id: nameField
				objectName: "nameField"
				x: 20
				y: 44
				width: parent.width - 40
				height: 28
				maximumLength: 100
				visible: root.task === "saveAs" || root.task === "rename"
				onTextChanged: root.error = ""
				onAccepted: root.confirm()
			}
			Row {
				anchors.bottom: parent.bottom
				anchors.bottomMargin: 10
				anchors.horizontalCenter: parent.horizontalCenter
				height: 30
				spacing: 20
				DarkButton {
					width: 120
					height: parent.height
					text: "Cancel"
					onClicked: root.cancel()
				}
				DarkButton {
					objectName: "confirmButton"
					width: 120
					height: parent.height
					text: ({"saveAs": "Save", "rename": "Rename", "delete": "Delete", "reset": "Reset"})[root.task] || ""
					onClicked: root.confirm()
				}
			}
		}
	}
}

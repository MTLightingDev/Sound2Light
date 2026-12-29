// Copyright (c) 2026 Proactive LLC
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
import QtQuick.Layouts 1.2

import "style"  // import all files in style dir

// ---------- Bar at the top of the main window: preset, audio input, console, monitor and output ----------
Rectangle {
	id: root
	color: "#272727"

	ConsoleState { id: consoleState }

	RowLayout {
		anchors.fill: parent
		anchors.leftMargin: 4
		anchors.rightMargin: 4
		spacing: 4

		// ------------------------------ Preset ------------------------------
		DarkButton {
			objectName: "presetButton"
			Layout.fillWidth: true
			Layout.minimumWidth: 60
			Layout.maximumWidth: 260
			Layout.preferredHeight: 34
			text: (controller.presetName || "No preset") + (controller.presetChangedButNotSaved ? " (edited)" : "")
			tooltip: "Preset: " + text + ". Click to load, save or manage presets."
			Accessible.name: "Presets: " + text
			onClicked: controller.openDialog("qrc:/qml/PresetsDialog.qml")
		}
		DarkButton {
			objectName: "saveButton"
			Layout.preferredWidth: 70
			Layout.preferredHeight: 34
			visible: controller.presetChangedButNotSaved
			text: "Save"
			tooltip: "Save the changes to the preset"
			onClicked: controller.saveCurrentPreset()
		}

		// ------------------------------ Undo ------------------------------
		DarkButton {
			objectName: "undoButton"
			Layout.preferredWidth: 60
			Layout.preferredHeight: 34
			text: "Undo"
			enabled: controller.canUndo
			fontColor: enabled ? "#b5b7ba" : "#777"
			tooltip: "Undo " + controller.undoName
			onClicked: controller.undo()
		}
		DarkButton {
			objectName: "redoButton"
			Layout.preferredWidth: 60
			Layout.preferredHeight: 34
			text: "Redo"
			enabled: controller.canRedo
			fontColor: enabled ? "#b5b7ba" : "#777"
			tooltip: "Redo " + controller.redoName
			onClicked: controller.redo()
		}

		Item { Layout.fillWidth: true }  // spacer

		// ------------------------------ Audio Input ------------------------------
		DarkButton {
			id: inputButton
			objectName: "inputButton"
			property string inputName: controller.getActiveInputName()
			Layout.fillWidth: true
			Layout.minimumWidth: 60
			Layout.maximumWidth: 220
			Layout.preferredHeight: 34
			text: inputName || "No audio input"
			tooltip: "Audio input: " + text + ". Click to change it."
			Accessible.name: "Audio input: " + text
			onClicked: controller.openDialog("qrc:/qml/AudioInputDialog.qml")
			Connections {
				target: controller
				function onInputChanged() { inputButton.inputName = controller.getActiveInputName() }
			}
		}

		// ------------------------------ Console ------------------------------
		DarkButton {
			id: consoleButton
			objectName: "consoleButton"
			property string details: consoleState.details
			Layout.fillWidth: true
			Layout.minimumWidth: 80
			Layout.maximumWidth: 260
			Layout.preferredHeight: 34
			text: consoleState.text
			tooltip: details + ". Click to change it."
			Accessible.name: "Console: " + text + ", " + details
			onClicked: controller.openDialog("qrc:/qml/ConsoleDialog.qml")

			Connections {
				target: controller
				function onPacketSent() { sentTimer.restart() }
				function onMessageReceived() { receivedTimer.restart() }
			}
			// they stop when there was no message for 200 ms:
			Timer { id: sentTimer; interval: 200 }
			Timer { id: receivedTimer; interval: 200 }
		}
		Item {
			Layout.preferredWidth: 32
			Layout.preferredHeight: 34
			Column {
				anchors.verticalCenter: parent.verticalCenter
				spacing: 2
				Repeater {
					model: ["Out", "In"]
					Row {
						spacing: 4
						Rectangle {
							width: 8
							height: 8
							radius: 4
							anchors.verticalCenter: parent.verticalCenter
							color: index === 0 && !consoleState.connected ? "red"
									: (index === 0 ? sentTimer : receivedTimer).running ? "lightgreen" : "#9a9da1"
						}
						GreyText {
							text: modelData
							font.pointSize: 8
						}
					}
				}
			}
			HelpTip { text: "Green while messages are sent or received, red without a connection" }
		}

		// ------------------------------ Monitor ------------------------------
		DarkButton {
			objectName: "monitorButton"
			Layout.preferredWidth: 90
			Layout.preferredHeight: 34
			text: "Monitor"
			tooltip: "Lists the messages that are sent and received"
			onClicked: controller.openDialog("qrc:/qml/OscLogDialog.qml")
		}

		Item { Layout.fillWidth: true }  // spacer

		// ------------------------------ Output ------------------------------
		DarkButton {
			id: outputButton
			objectName: "outputButton"
			property bool isOn: controller.getOscEnabled()
			Layout.preferredWidth: 150
			Layout.minimumWidth: 110
			Layout.preferredHeight: 40
			text: isOn ? "Output on" : "Output off"
			fontPointSize: 13
			fontColor: isOn ? "lightgreen" : "#FF9A73"
			highlighted: true
			highlightColor: isOn ? "lightgreen" : "#FF6633"
			tooltip: isOn ? "Messages are sent. Click to stop, this also releases everything that is on."
						  : "Nothing is sent. Click to send messages again."
			onClicked: controller.setOscEnabled(!isOn)
			Connections {
				target: controller
				function onSettingsChanged() { outputButton.isOn = controller.getOscEnabled() }
			}
		}
	}
}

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
import QtQuick.Dialogs 1.2

import "style"  // import all files in style dir

// --------------------- A dialog containing the application settings -------------
Dialog {
	id: root
	title: "Settings"
	modality: Qt.platform.os == "osx" ? Qt.NonModal : Qt.ApplicationModal

	property string inputName: controller.getActiveInputName()

	contentItem: Item {
		implicitWidth: 380
		implicitHeight: graphicsRow.visible ? 340 : 270

		DarkBlueStripedBackground {}
		EscapeToClose { target: root }
		ConsoleState { id: consoleState }
		Connections {
			target: controller
			function onInputChanged() { root.inputName = controller.getActiveInputName() }
		}

		Column {
			anchors.margins: 10
			anchors.fill: parent
			spacing: 10

			// ----------------------- Audio Input and Console ----------------------
			// only shows what is used, each has its own dialog
			Repeater {
				model: [{name: "Audio Input", dialog: "AudioInputDialog"}, {name: "Console", dialog: "ConsoleDialog"}]
				Item {
					objectName: modelData.dialog + "Row"
					property string current: index === 0 ? (root.inputName || "No audio input") : consoleState.text
					width: parent.width
					height: 50
					Column {
						anchors.verticalCenter: parent.verticalCenter
						anchors.left: parent.left
						anchors.right: changeButton.left
						anchors.rightMargin: 10
						GreyText {
							text: modelData.name
							font.pointSize: 8
						}
						GreyText {
							width: parent.width
							elide: Text.ElideRight
							textFormat: Text.PlainText
							text: current
							color: "white"
						}
						GreyText {
							width: parent.width
							elide: Text.ElideRight
							visible: index === 1
							text: consoleState.details
						}
					}
					DarkButton {
						id: changeButton
						objectName: modelData.dialog + "Button"
						anchors.verticalCenter: parent.verticalCenter
						anchors.right: parent.right
						width: 100
						height: 34
						text: "Change..."
						Accessible.name: "Change " + modelData.name + ", now " + current
						onClicked: controller.openDialog("qrc:/qml/" + modelData.dialog + ".qml")
					}
				}
			}

			// ----------------------- Graphics (Windows only) ----------------------
			Row {
				id: graphicsRow
				objectName: "graphicsRow"
				width: parent.width
				height: visible ? 30 : 0
				visible: Qt.platform.os === "windows"

				CenterLabel {
					width: parent.width  * 0.5
					height: parent.height
					text: "Graphics:"
				}

				DarkComboBox {
					objectName: "graphics"
					property bool initialized: false
					width: parent.width  * 0.5
					height: parent.height
					model: ["Direct3D", "OpenGL"]
					Accessible.name: "Graphics"
					Component.onCompleted: {
						currentIndex = controller.getUseOpenGl() ? 1 : 0
						initialized = true
					}
					onCurrentIndexChanged: if (initialized) controller.setUseOpenGl(currentIndex === 1)
				}
			}
			GreyText {
				width: parent.width
				height: visible ? 20 : 0
				visible: graphicsRow.visible
				text: "A change applies at the next start"
				font.pointSize: 8
				horizontalAlignment: Text.AlignRight
				verticalAlignment: Text.AlignVCenter
			}

			// ----------------------- OK, About and Report Button ----------------------

			DarkButton {
				width: parent.width
				height: 30
				text: "About"
				highlightColor: "#555"
				highlighted: true
				onClicked: controller.openDialog("qrc:/qml/AboutDialog.qml")
			}

			DarkButton {
				width: parent.width
				height: 30
				text: "Save Diagnostic Report"
				highlightColor: "#555"
				highlighted: true
				onClicked: controller.saveDiagnosticReport()
			}

			DarkButton {
				width: parent.width
				height: 40
				text: "OK"
				onClicked: {
					root.close()
					controller.dialogIsClosed(root)
				}
			}
		}
	}
}

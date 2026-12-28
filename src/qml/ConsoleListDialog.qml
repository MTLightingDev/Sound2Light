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
import QtQuick.Dialogs 1.2

import "style"  // import all files in style dir

// --------------------- A dialog that finds Eos consoles on the network -------------
Dialog {
	id: root
	title: "Find Console"
	modality: Qt.platform.os == "osx" ? Qt.NonModal : Qt.ApplicationModal

	onVisibleChanged: if (visible) consoleFinder.search()

	contentItem: Item {
		implicitWidth: 360
		implicitHeight: 440

		DarkBlueStripedBackground {}

		Column {
			anchors.margins: 10
			anchors.fill: parent
			spacing: 10

			GreyText {
				id: status
				width: parent.width
				height: 20
				verticalAlignment: Text.AlignVCenter
				text: {
					if (consoleFinder.searching) return "Searching for Eos consoles..."
					var count = consoleFinder.consoles.length
					if (count === 0) return "No Eos console found"
					return "Click the console to use:"
				}
			}

			ScrollView {
				width: parent.width
				height: parent.height - status.height - note.height - connectionArea.height - 30
						- (3 + (connectionArea.visible ? 1 : 0)) * parent.spacing
				ListView {
					id: list
					objectName: "consoleList"
					model: consoleFinder.consoles
					clip: true
					spacing: 4
					delegate: DarkButton {
						id: button
						property string current: controller.getOscIpAddress()
						width: list.width
						height: 48
						highlighted: modelData.address === current
						highlightColor: "lightgreen"
						tooltip: modelData.show ? "Show: " + modelData.show : ""
						Accessible.name: "Use " + modelData.name + ", " + modelData.address
						onClicked: controller.useConsole(modelData.address)

						Connections {
							target: controller
							function onAddressChanged() { button.current = controller.getOscIpAddress() }
						}

						Column {
							anchors.verticalCenter: parent.verticalCenter
							anchors.left: parent.left
							anchors.right: parent.right
							anchors.margins: 10
							GreyText {
								width: parent.width
								elide: Text.ElideRight
								text: modelData.name || modelData.address
								textFormat: Text.PlainText
								color: "white"
							}
							GreyText {
								width: parent.width
								elide: Text.ElideRight
								textFormat: Text.PlainText
								text: [modelData.address, modelData.model, modelData.version].filter(function(s) { return s }).join("  -  ")
							}
						}
					}
				}
			}

			// ---------------- Connections of the chosen console -------------
			Column {
				id: connectionArea
				width: parent.width
				height: visible ? implicitHeight : 0
				visible: connectionCheck.address !== ""
				spacing: 4

				GreyText {
					width: parent.width
					wrapMode: Text.WordWrap
					text: {
						var count = connectionCheck.connections.length
						if (connectionCheck.running) return "Checking ports of " + connectionCheck.address + ", TCP first..."
						if (count) return "Working connections. The green one is used:"
						return "The console does not answer on any known port. Switch on OSC RX and OSC TX there. For UDP, "
								+ "its TX IP address must be this computer. Protocol and ports were not changed."
					}
				}
				Repeater {
					model: connectionCheck.connections
					delegate: DarkButton {
						id: connectionButton
						property bool used: controller.isUsedConnection(modelData)
						width: connectionArea.width
						height: 28
						text: modelData.text
						highlighted: used
						highlightColor: "lightgreen"
						enabled: !connectionCheck.running
						onClicked: controller.useConnection(modelData)

						Connections {
							target: controller
							function onSettingsChanged() { connectionButton.used = controller.isUsedConnection(modelData) }
						}
					}
				}
			}

			GreyText {
				id: note
				width: parent.width
				height: visible ? implicitHeight : 0
				visible: !consoleFinder.searching && text && !connectionArea.visible
				wrapMode: Text.WordWrap
				textFormat: Text.PlainText
				text: consoleFinder.note || (consoleFinder.consoles.length ? ""
					: "Other brands can't be found this way. Type the address in the Settings instead.")
			}

			Row {
				width: parent.width
				spacing: 10
				DarkButton {
					width: (parent.width - 10) / 2
					height: 30
					text: "Search Again"
					enabled: !consoleFinder.searching
					onClicked: consoleFinder.search()
				}
				DarkButton {
					width: (parent.width - 10) / 2
					height: 30
					text: "Close"
					onClicked: {
						root.close()
						controller.dialogIsClosed(root)
					}
				}
			}
		}
	}
}

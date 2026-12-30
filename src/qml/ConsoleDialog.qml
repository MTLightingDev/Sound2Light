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

// --------------------- A dialog to choose the console, by a search or by its address -------------
Dialog {
	id: root
	title: "Console"
	modality: Qt.platform.os == "osx" ? Qt.NonModal : Qt.ApplicationModal

	onVisibleChanged: {
		if (visible) {
			ipAddress.text = controller.getOscIpAddress()
			// other brands can't be found, so there is no need to ask the network for them:
			if (controller.getConsoleType() === "Eos") consoleFinder.search()
		} else {
			ipAddress.apply()
		}
	}

	contentItem: Item {
		implicitWidth: 380
		implicitHeight: 640

		DarkBlueStripedBackground {}
		EscapeToClose {
			target: root
			onAboutToClose: ipAddress.text = controller.getOscIpAddress()  // closing applies it
		}

		Column {
			anchors.margins: 10
			anchors.fill: parent
			spacing: 10

			GreyText {
				id: status
				property bool searched: false
				width: parent.width
				height: 20
				verticalAlignment: Text.AlignVCenter
				text: {
					if (consoleFinder.searching) return "Searching for Eos consoles..."
					var count = consoleFinder.consoles.length
					if (count === 0) return searched ? "No Eos console found" : "Eos consoles can be found on the network:"
					return "Click the console to use:"
				}
				Component.onCompleted: searched = consoleFinder.searching
				Connections {
					target: consoleFinder
					function onSearchingChanged() { if (consoleFinder.searching) status.searched = true }
				}
			}

			ScrollView {
				width: parent.width
				height: Math.max(0, parent.height - status.height - searchButton.height - note.height - connectionArea.height
						- manualArea.height - okButton.height
						- (4 + (note.visible ? 1 : 0) + (connectionArea.visible ? 1 : 0)) * parent.spacing)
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
						tooltip: [modelData.show ? "Show: " + modelData.show : "", modelData.warning
							? "This address may be out of date or belong to another console. If it does not work, compare it with the address shown at the console." : ""].filter(function(s) { return s }).join("\n")
						Accessible.name: "Use " + modelData.name + ", " + modelData.address + (modelData.warning ? ", " + modelData.warning : "")
						onClicked: {
							controller.useConsole(modelData.address)
							ipAddress.text = controller.getOscIpAddress()  // replaces an address that wasn't completed
						}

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
								text: [modelData.address, modelData.warning, modelData.model, modelData.version].filter(function(s) { return s }).join("  -  ")
								color: modelData.warning ? "#FF9A73" : "#b5b7ba"
							}
						}
					}
				}
			}

			DarkButton {
				id: searchButton
				width: parent.width
				height: 30
				text: status.searched ? "Search Again" : "Search"
				enabled: !consoleFinder.searching
				tooltip: "Finds Eos consoles and ETCnomad on the network"
				onClicked: consoleFinder.search()
			}

			// ---------------- Connections of the chosen console -------------
			Column {
				id: connectionArea
				width: parent.width
				height: visible ? implicitHeight : 0
				// the result of an earlier check is of no use after the address was changed:
				property string current: controller.getOscIpAddress()
				visible: connectionCheck.address !== "" && connectionCheck.address === current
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
				visible: !consoleFinder.searching && status.searched && text !== "" && !connectionArea.visible
				wrapMode: Text.WordWrap
				textFormat: Text.PlainText
				text: consoleFinder.note || (consoleFinder.consoles.length ? ""
					: "Other brands can't be found this way. Type the address below instead.")
			}

			// ---------------- Address and ports, for all consoles -------------
			Column {
				id: manualArea
				width: parent.width

				// ----------------------- Console Type ----------------------
				Row {
					width: parent.width
					height: 30

					CenterLabel {
						width: parent.width  * 0.5
						height: parent.height
						text: "Console Type:"
					}

					DarkComboBox {
						id: consoleTypeBox
						property var consoleTypes: ["Eos", "Cobalt 7.2", "Cobalt 7.3+", "ColorSource", "Hog 4"]
						width: parent.width  * 0.5
						height: parent.height
						model: consoleTypes
						Accessible.name: "Console Type"
						currentIndex: consoleTypes.indexOf(controller.getConsoleType())
						Connections {
							target: controller
							function onSettingsChanged() { consoleTypeBox.currentIndex = consoleTypeBox.consoleTypes.indexOf(controller.getConsoleType()) }
						}
						onCurrentTextChanged: {
							if (currentText && currentText !== controller.getConsoleType()) {
								controller.setConsoleType(currentText)
							}
						}
					}
				}

				// ----------------------- OSC IP Address ----------------------
				Row {
					width: parent.width
					height: 30
					CenterLabel {
						width: parent.width  * 0.5
						height: parent.height
						text: "OSC IP Address:"
					}
					DarkTextField {
						id: ipAddress
						objectName: "ipAddress"
						readonly property bool valid: controller.isIpAddress(text.trim())
						width: parent.width  * 0.5
						height: parent.height
						text: controller.getOscIpAddress()
						Accessible.name: "OSC IP Address"

						// Not while typing, because each change interrupts the connection. Returns false if this is not an address.
						function apply() {
							if (valid && controller.getOscIpAddress() !== text.trim()) controller.setOscIpAddress(text.trim())
							return valid
						}
						onEditingFinished: apply()
					}
				}
				GreyText {
					id: addressError
					width: parent.width
					height: visible ? 20 : 0
					visible: !ipAddress.valid && !ipAddress.activeFocus
					text: "Enter an address like 10.101.1.20"
					color: "#FF9A73"
					horizontalAlignment: Text.AlignRight
					verticalAlignment: Text.AlignVCenter
				}

				Connections {
					target: controller
					function onAddressChanged() {
						ipAddress.text = controller.getOscIpAddress()
						connectionArea.current = controller.getOscIpAddress()
					}
					function onSettingsChanged() {
						protocolBox.update()
						udpTxPortInput.value = controller.getOscUdpTxPort()
						udpRxPortInput.value = controller.getOscUdpRxPort()
						tcpPortInput.value = controller.getOscTcpPort()
					}
				}

				// ----------------------- OSC Protocol ----------------------
				Row {
					width: parent.width
					height: 30

					CenterLabel {
						width: parent.width  * 0.5
						height: parent.height
						text: "OSC Protocol:"
					}

					DarkComboBox {
						id: protocolBox
						property var protocols: ["UDP", "TCP 1.0", "TCP 1.1"]
						property bool initialized: false
						width: parent.width  * 0.5
						height: parent.height
						model: protocols
						Accessible.name: "OSC Protocol"
						Component.onCompleted: {
							update()
							initialized = true
						}
						function update() {
							var tcp = controller.getUseTcp()
							var osc_1_1 = controller.getUseOsc_1_1()
							if (tcp) {
								if (osc_1_1) {
									currentIndex = protocols.indexOf("TCP 1.1")
								} else {
									currentIndex = protocols.indexOf("TCP 1.0")
								}
							} else {
								currentIndex = protocols.indexOf("UDP")
							}
						}
						onCurrentTextChanged: {
							if (!initialized) return
							if (currentText === "UDP") {
								controller.setUseTcp(false)
							} else if (currentText === "TCP 1.0") {
								controller.setUseTcp(true)
								controller.setUseOsc_1_1(false)
							} else if (currentText === "TCP 1.1") {
								controller.setUseTcp(true)
								controller.setUseOsc_1_1(true)
							}
						}
					}
				}

				// ----------------------- OSC Ports ----------------------
				Connections {
					target: controller
					function onUseTcpChanged() {
						udpTxPort.visible = !controller.getUseTcp()
						udpRxPort.visible = !controller.getUseTcp()
						tcpPort.visible = controller.getUseTcp()
					}
				}

				// ------------ OSC UDP Tx Port
				Row {
					id: udpTxPort
					width: parent.width
					height: visible ? 30 : 0
					visible: !controller.getUseTcp()

					CenterLabel {
						width: parent.width  * 0.5
						height: parent.height
						text: "OSC UDP Tx Port:"
					}
					NumericInput {
						width: parent.width  * 0.5
						height: parent.height
						minimumValue: 0
						maximumValue: 65535
						steps: false  // each change interrupts the connection
						id: udpTxPortInput
						value: controller.getOscUdpTxPort()
						label: "OSC UDP Tx Port"
						help: "The port the console receives on"
						onValueChanged: if (controller.getOscUdpTxPort() !== value) controller.setOscUdpTxPort(value)
					}
				}

				// ------------ OSC UDP Rx Port
				Row {
					id: udpRxPort
					width: parent.width
					height: visible ? 30 : 0
					visible: !controller.getUseTcp()

					CenterLabel {
						width: parent.width  * 0.5
						height: parent.height
						text: "OSC UDP Rx Port:"
					}
					NumericInput {
						width: parent.width  * 0.5
						height: parent.height
						minimumValue: 0
						maximumValue: 65535
						steps: false  // each change interrupts the connection
						id: udpRxPortInput
						value: controller.getOscUdpRxPort()
						label: "OSC UDP Rx Port"
						help: "The port the console sends to"
						onValueChanged: if (controller.getOscUdpRxPort() !== value) controller.setOscUdpRxPort(value)
					}
				}

				// ------------ OSC TCP Port
				Row {
					id: tcpPort
					width: parent.width
					height: visible ? 30 : 0
					visible: controller.getUseTcp()

					CenterLabel {
						width: parent.width  * 0.5
						height: parent.height
						text: "OSC TCP Port:"
					}
					NumericInput {
						width: parent.width  * 0.5
						height: parent.height
						minimumValue: 0
						maximumValue: 65535
						steps: false  // each change interrupts the connection
						id: tcpPortInput
						value: controller.getOscTcpPort()
						label: "OSC TCP Port"
						onValueChanged: if (controller.getOscTcpPort() !== value) controller.setOscTcpPort(value)
					}
				}
			}

			DarkButton {
				id: okButton
				width: parent.width
				height: 40
				text: "OK"
				onClicked: {
					if (!ipAddress.apply()) {
						ipAddress.focus = false  // shows the hint
						return
					}
					root.close()
					controller.dialogIsClosed(root)
				}
			}
		}
	}
}

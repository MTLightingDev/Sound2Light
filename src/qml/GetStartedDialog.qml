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

// --------------------- The first steps: sound, console and a light that reacts -------------
// It opens by itself only at the first start, see MainController::initAfterQmlIsLoaded(). Each step shows if it works.
Dialog {
	id: root
	title: "Get Started"
	modality: Qt.NonModal

	// (UDP can't confirm the connection, so there the light is the proof)
	readonly property bool allDone: soundStep.done && (consoleStep.done || !consoleState.useTcp) && lightStep.done

	onVisibleChanged: {
		if (visible) {
			inputBox.refresh()
			ipAddress.text = controller.getOscIpAddress()
		} else {
			testButton.release()  // nothing may stay on if it is closed while the button is held
		}
	}

	contentItem: Item {
		implicitWidth: 420
		implicitHeight: column.implicitHeight + 30

		DarkBlueStripedBackground {}
		EscapeToClose { target: root }

		ConsoleState { id: consoleState }

		Column {
			id: column
			x: 15
			y: 15
			width: parent.width - 30
			spacing: 10

			// ----------------------- Sound ----------------------
			SetupStep {
				id: soundStep
				objectName: "soundStep"
				title: "1. Hear the music"
				property string input: controller.getActiveInputName()
				property bool isOpen: controller.isInputOpen()
				done: isOpen && meter.heard
				status: !input ? "Choose an audio input. Without one, use the test music."
					: !isOpen ? "This input could not be opened. Choose another one, or the test music."
					: done ? "Sound is arriving." + (input.indexOf("Test:") === 0 ? " The next start uses your audio device again." : "")
					: "No sound yet. Play music, or choose the test music."
						+ (Qt.platform.os === "osx" ? " The Mac must allow Sound2Light to use the microphone." : "")

				DarkComboBox {
					id: inputBox
					objectName: "setupInput"
					property var inputs: []
					width: parent.width
					height: 30
					Accessible.name: "Audio input"
					help: "Where the music comes from"
					model: inputs
					function refresh() {
						inputs = controller.getAvailableInputs()
						currentIndex = inputs.indexOf(controller.getActiveInputName())
					}
					onActivated: if (inputs[index] !== controller.getActiveInputName()) controller.setInputByName(inputs[index])
				}
				Rectangle {
					id: meter
					objectName: "setupMeter"
					property real level: 0  // 0 to 1, for -60 to 0 dB
					property bool heard: false
					width: parent.width
					height: 10
					radius: 5
					color: "#333"
					Rectangle {
						width: Math.max(parent.level > 0 ? parent.height : 0, parent.width * parent.level)
						height: parent.height
						radius: 5
						color: "lightgreen"
					}
					Timer {
						interval: 50
						running: root.visible
						repeat: true
						onTriggered: {
							var peak = controller.getInputLevel()
							var level = peak > 0 ? Math.max(0, Math.min(1, 1 + 20 * Math.log(peak) / Math.LN10 / 60)) : 0
							meter.level = Math.max(level, meter.level - 0.03)  // falls slowly
							if (level > 0.2) meter.heard = true  // louder than the noise of an open input
						}
					}
				}
				Connections {
					target: controller
					function onInputChanged() {
						meter.heard = false
						meter.level = 0
						soundStep.input = controller.getActiveInputName()
						soundStep.isOpen = controller.isInputOpen()
						inputBox.currentIndex = inputBox.inputs.indexOf(soundStep.input)
					}
				}
			}

			// ----------------------- Console ----------------------
			SetupStep {
				id: consoleStep
				objectName: "consoleStep"
				title: "2. Reach the console"
				property string address: controller.getOscIpAddress()
				property string consoleType: controller.getConsoleType()
				readonly property bool isEos: consoleType === "Eos"
				readonly property bool wasChecked: connectionCheck.address !== "" && connectionCheck.address === address
				readonly property bool answered: wasChecked && !connectionCheck.running && connectionCheck.connections.length > 0
				done: consoleState.useTcp ? consoleState.connected : answered
				status: wasChecked && connectionCheck.running ? "Checking the ports of " + address + "..."
					: done ? (consoleState.useTcp ? "Connected to " + consoleType + " at " : consoleType + " answered at ") + address + "."
					: wasChecked && !answered ? "No answer. Check the address, and switch on OSC RX and OSC TX at the console."
					: !consoleState.useTcp ? "Sending, not confirmed. UDP can't tell if the console is listening. Try a light below."
					: "Not connected yet. Search for your console, or type its address."

				Row {
					width: parent.width
					height: 30
					spacing: 5
					DarkTextField {
						id: ipAddress
						objectName: "setupAddress"
						readonly property bool valid: controller.isIpAddress(text.trim())
						width: (parent.width - 10) / 3
						height: parent.height
						text: controller.getOscIpAddress()
						placeholderText: "10.101.1.20"
						Accessible.name: "Address of the console"
						// (not when it only loses the focus, because this interrupts a working connection)
						onAccepted: connectButton.connect()
					}
					DarkButton {
						id: connectButton
						objectName: "setupConnect"
						width: (parent.width - 10) / 3
						height: parent.height
						text: "Connect"
						fontColor: enabled ? "#b5b7ba" : "#777"
						enabled: ipAddress.valid && !connectionCheck.running
						tooltip: ipAddress.valid ? "Uses this address" : "Enter an address like 10.101.1.20"
						function connect() {
							if (!enabled) return
							var address = ipAddress.text.trim()
							if (consoleStep.isEos) controller.useConsole(address)  // finds the port as well
							else controller.setOscIpAddress(address)
						}
						onClicked: connect()
					}
					DarkButton {
						objectName: "setupSearch"
						width: (parent.width - 10) / 3
						height: parent.height
						text: consoleFinder.searching ? "Searching..." : "Find Eos"
						fontColor: enabled ? "#b5b7ba" : "#777"
						enabled: !consoleFinder.searching
						tooltip: "Finds Eos consoles and ETCnomad on the network"
						onClicked: { foundConsoles.searched = true; consoleFinder.search() }
					}
				}
				ScrollView {
					id: foundConsoles
					property bool searched: false
					width: parent.width
					height: 64
					ListView {
						objectName: "setupConsoles"
						model: foundConsoles.searched ? consoleFinder.consoles : []
						clip: true
						delegate: DarkButton {
							width: ListView.view ? ListView.view.width : 0
							height: 32
							text: (modelData.name ? modelData.name + ", " : "") + modelData.address + (modelData.warning ? " (" + modelData.warning + ")" : "")
							tooltip: modelData.warning
								? "This address may be out of date or belong to another console. If it does not work, compare it with the address shown at the console." : ""
							highlighted: modelData.address === consoleStep.address
							Accessible.name: "Use " + text
							onClicked: controller.useConsole(modelData.address)
						}
						GreyText {
							anchors.fill: parent
							visible: parent.count === 0
							wrapMode: Text.WordWrap
							textFormat: Text.PlainText
							text: !foundConsoles.searched ? "Consoles that are found appear here." : consoleFinder.searching ? ""
								: consoleFinder.note || "No Eos console found. Type its address instead."
						}
					}
				}
				DarkButton {
					objectName: "setupMore"
					width: parent.width
					height: 30
					text: "Other Brands, Protocol and Ports..."
					onClicked: controller.openDialog("qrc:/qml/ConsoleDialog.qml")
				}
				Connections {
					target: controller
					function onAddressChanged() {
						consoleStep.address = controller.getOscIpAddress()
						ipAddress.text = consoleStep.address
					}
					function onSettingsChanged() { consoleStep.consoleType = controller.getConsoleType() }
				}
			}

			// ----------------------- First light ----------------------
			SetupStep {
				id: lightStep
				objectName: "lightStep"
				title: "3. Move a light"
				property string bassMessage
				property string bassLabel
				property bool outputIsOn: controller.getOscEnabled()
				// the same messages as in OscMessagesEosArea.qml, so that they can be edited there
				readonly property bool isChannel: targetBox.currentIndex === 0
				readonly property string path: "/eos/user/<USER>/" + (isChannel ? "chan/" : "sub/") + targetNumber.value + "="
				readonly property string onMessage: path + maximum
				readonly property int maximum: isChannel ? 100 : 1
				readonly property string offMessage: path + 0
				readonly property string label: (isChannel ? "Channel " : "Sub ") + targetNumber.value

				done: consoleStep.isEos ? bassMessage === onMessage : bassMessage !== ""
				status: done ? (bassController.muted ? "Bass is muted. Unmute it in the main window."
							: !outputIsOn ? "The output is off. Switch it on in the main window."
							: "Bass switches " + (consoleStep.isEos ? label : bassLabel) + " in time with the music.")
					: !consoleStep.isEos ? "In the main window, click \"Not assigned\" under Bass and choose what it sends. Then hold Test there."
					: bassMessage ? "Bass sends " + bassLabel + " now. The button on the right replaces it."
					: "Hold the button on the left. When your light reacts, let Bass control it."

				function update() {
					bassMessage = bassController.getOnMessage() || bassController.getOffMessage() || bassController.getLevelMessage()
					bassLabel = bassController.oscLabelText || bassMessage
				}
				Component.onCompleted: update()
				Connections {
					target: bassController
					function onOscLabelTextChanged() { lightStep.update() }
					function onPresetChanged() { lightStep.update() }
				}
				Connections {
					target: controller
					function onSettingsChanged() { lightStep.outputIsOn = controller.getOscEnabled() }
				}

				Row {
					width: parent.width
					height: 30
					spacing: 5
					visible: consoleStep.isEos
					DarkComboBox {
						id: targetBox
						objectName: "setupTarget"
						width: (parent.width - 5) / 2
						height: parent.height
						Accessible.name: "Kind of target"
						model: ["Channel", "Submaster"]
					}
					NumericInput {
						id: targetNumber
						objectName: "setupNumber"
						width: (parent.width - 5) / 2
						height: parent.height
						label: targetBox.currentText
						help: "Choose a light that may be switched on now"
						minimumValue: 1
						maximumValue: 9999
						value: 1
					}
				}
				Row {
					width: parent.width
					height: 40
					spacing: 5
					visible: consoleStep.isEos
					DarkButton {
						id: testButton
						objectName: "setupTest"
						property string releaseMessage  // belongs to the message sent last
						width: (parent.width - 5) / 2
						height: parent.height
						text: "Hold to Test"
						fontColor: enabled ? "#b5b7ba" : "#777"
						enabled: !consoleState.useTcp || consoleState.connected
						tooltip: "Switches it to full while you hold the button"
						Accessible.name: "Test " + lightStep.label
						function release() {
							if (releaseMessage) controller.sendOscTestMessage(releaseMessage)
							releaseMessage = ""
						}
						onPressedChanged: {
							if (!pressed) return release()
							releaseMessage = lightStep.offMessage
							controller.sendOscTestMessage(lightStep.onMessage)
						}
					}
					DarkButton {
						objectName: "setupAssign"
						width: (parent.width - 5) / 2
						height: parent.height
						text: "Let Bass Control It"
						fontColor: enabled ? "#b5b7ba" : "#777"
						enabled: !lightStep.done
						tooltip: "The light follows the bass of the music. This can be undone."
						onClicked: bassController.setOscMessages(lightStep.onMessage, lightStep.offMessage, "", 0, lightStep.maximum, lightStep.label)
					}
				}
			}

			DarkButton {
				objectName: "setupClose"
				width: parent.width
				height: 40
				text: root.allDone ? "Done" : "Finish Later"
				highlighted: root.allDone
				tooltip: "You can open this window again in the Help menu"
				onClicked: {
					root.close()
					controller.dialogIsClosed(root)
				}
			}
		}
	}
}

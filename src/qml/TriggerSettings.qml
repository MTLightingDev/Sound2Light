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

import "style"  // import all files in style dir

// ---------- Contains controls to change the parameters of a BandpassTrigger ------------
// --- Can also be used for an Envelope Trigger
Item {
	id: root
	property string triggerName: ""
	property QtObject triggerController
	property color color: "darkblue"
	property bool detailsVisible: false
	property bool isBandpass: true
	readonly property Item sendsItem: sendsButton  // the message window opens above it

	TriggerLight {
		id: light
		triggerController: root.triggerController
	}

	Rectangle {  // colored background
		anchors.fill: parent
		color: root.color
		opacity: 0.2
	}

	Column {
		anchors.fill: parent

		// ------------------ Title with colorchanging Background -----------
		Item {
			width: parent.width
			height: 40

			Rectangle {
				// Green background, visible while trigger is active
				anchors.fill: parent
				visible: light.lit
				gradient: Gradient {
					GradientStop { position: 0 ; color: isBandpass ? Qt.lighter(root.color, 1.3) : Qt.rgba(0.3, 0.35, 0.7, 1) }
					GradientStop { position: 1 ; color: isBandpass ? Qt.lighter(root.color, 1.5) : Qt.rgba(0.3, 0.35, 0.9, 1) }
				}
			}

			Rectangle {
				// Trigger Feedback Animation
				// Blinks when trigger gets activated. It moves together with the graphs, because an Animation
				// would draw the window more often than they do.
				id: triggerFeedback
				property real startTime: 0
				anchors.fill: parent
				color: Qt.rgba(1, 1, 1, 0.4)
				opacity: 0
				Connections {
					target: triggerController
					function onActiveChanged() {
						if (!triggerController.active || triggerController.muted || !controller.liveView) return
						triggerFeedback.startTime = Date.now()
						triggerFeedback.opacity = 1
					}
				}
				Connections {
					target: controller
					function onDisplayUpdate() {
						if (triggerFeedback.opacity > 0) triggerFeedback.opacity = Math.pow(Math.max(0, 1 - (Date.now() - triggerFeedback.startTime) / 400), 3)
					}
					function onLiveViewChanged() { triggerFeedback.opacity = 0 }
				}
			}

			GreyText {
				anchors.fill: parent
				text: triggerName
				font.pointSize: 12
				horizontalAlignment: Text.AlignHCenter
				verticalAlignment: Text.AlignVCenter
				color: light.lit ? (isBandpass ? "#111" : "#FFF") : "#b5b7ba"
			}
		}

		// ---------------------------- Threshold ----------------------
		SliderWithIndicator {
			id: thresholdSlider
			width: parent.width
            height: parent.height - 40 - details.height - sendsButton.height - buttons.height
			value: triggerController.threshold
			onValueChanged: if (triggerController.threshold !== value) triggerController.threshold = value
			showIndicator: controller.liveView
			Accessible.name: triggerName + " Threshold"
			help: "Threshold. The trigger switches on when the level reaches it."

			Connections {
				target: controller
				function onDisplayUpdate() { if (thresholdSlider.visible) thresholdSlider.indicator = triggerController.getCurrentLevel() }
			}
		}
		Column {
			id: details
			visible: detailsVisible
			width: parent.width
            height: detailsVisible ? 30*5 : 0

			Column {  // ------------------ Frequency and Width - only visible if this is a Bandpass ---------
				width: parent.width
				height: 60
				// ---------------------------- Frequency ----------------------
				NumericInput {
					width: parent.width
					height: 30
					minimumValue: 20
					maximumValue: 22050
					stepSize: 1
					stepFactor: 0.05
					defaultValue: triggerController.defaults.midFreq
					suffix: " Hz"
					value: isBandpass ? triggerController.midFreq : 100
					label: triggerName + " Frequency"
					help: "Centre of the band"
					onValueChanged: if (triggerController.midFreq !== value) triggerController.midFreq = value
					visible: isBandpass
				}
				// ---------------------------- Width ----------------------
				NumericInput {
					width: parent.width
					height: 30
					minimumValue: 0.3
					maximumValue: 10
					decimals: 1
					stepSize: 0.1
					defaultValue: triggerController.defaults.width * 10
					value: isBandpass ? triggerController.width * 10 : 0.5
					label: triggerName + " Width"
					help: "Width of the band in octaves"
					onValueChanged: if (Math.abs(triggerController.width - value / 10) > 0.001) triggerController.width = value / 10
					visible: isBandpass
				}
			}


			// ---------------------------- On Delay ----------------------
			NumericInput {
				width: parent.width
				height: 30
				minimumValue: 0.0
				maximumValue: 20
				stepSize: 0.1
				decimals: 2
				suffix: " s"
				defaultValue: triggerController.defaults.onDelay
				value: triggerController.onDelay
				label: triggerName + " On Delay"
				help: "How long the level must stay above the threshold before the trigger switches on"
				onValueChanged: if (triggerController.onDelay !== value) triggerController.setOnDelay(value)
			}
			// ---------------------------- Off Delay ----------------------
			NumericInput {
				width: parent.width
				height: 30
				minimumValue: 0.0
				maximumValue: 20
				stepSize: 0.1
				decimals: 2
				suffix: " s"
				defaultValue: triggerController.defaults.offDelay
				value: triggerController.offDelay
				label: triggerName + " Off Delay"
				help: "How long the level must stay below the threshold before the trigger switches off"
				onValueChanged: if (triggerController.offDelay !== value) triggerController.setOffDelay(value)
			}
			// ---------------------------- Max Hold ----------------------
			NumericInput {
				width: parent.width
				height: 30
				minimumValue: 0.0
				maximumValue: 20
				stepSize: 0.1
				decimals: 2
				suffix: " s"
				textReplacement: (value <= 0.0) ? "Off" : ""
				defaultValue: triggerController.defaults.maxHold
				value: triggerController.maxHold
				label: triggerName + " Max on time"
				help: "The longest time the trigger stays on"
				onValueChanged: if (triggerController.maxHold !== value) triggerController.setMaxHold(value)
			}
		}  // details Column

		// ---------------------------- What this Trigger sends ----------------------
		DarkButton {
			id: sendsButton
			objectName: "sendsButton"
			property string target
			property string mode
			width: parent.width
			height: 44
			tooltip: "Choose what " + triggerName + " sends"
			Accessible.name: triggerName + " sends: " + target + ", " + mode
			onClicked: controller.openDialog("qrc:/qml/OscMessageDialog.qml", "trigger", root)

			function update() {
				var level = triggerController.getLevelMessage()
				var message = triggerController.getOnMessage() || triggerController.getOffMessage() || level
				target = message ? (triggerController.oscLabelText || message) : "Not assigned"
				mode = !message ? "Click to assign" : level ? "Level" : "Switch"
				testButton.enabled = message !== ""
			}
			Component.onCompleted: update()
			Connections {
				target: triggerController
				function onOscLabelTextChanged() { sendsButton.update() }
				function onPresetChanged() { sendsButton.update() }
			}

			Column {
				anchors.verticalCenter: parent.verticalCenter
				x: 10
				width: parent.width - 20
				GreyText {
					width: parent.width
					text: sendsButton.target
					textFormat: Text.PlainText
					elide: Text.ElideRight
					horizontalAlignment: Text.AlignHCenter
					color: "#e4e6e9"
				}
				GreyText {
					width: parent.width
					text: sendsButton.mode
					font.pointSize: 9
					horizontalAlignment: Text.AlignHCenter
				}
			}
		}

		// ------------------------------- Test and Mute ---------------------------
		Row {
			id: buttons
			width: parent.width
			height: 30
			DarkButton {
				id: testButton
				objectName: "testButton"
				property string releaseMessage  // belongs to the message sent last, the trigger may be changed until then
				width: parent.width / 2
				height: parent.height
				text: "Test"
				fontColor: enabled ? "#b5b7ba" : "#777"
				tooltip: "Sends the message while you hold the button, even if the output is off"
				Accessible.name: "Test " + triggerName
				onPressedChanged: {
					if (pressed) {
						var on = triggerController.getOnMessage()
						var level = triggerController.getLevelMessage()
						releaseMessage = triggerController.getOffMessage() || (level ? level + triggerController.getMinLevelValue() : "")
						if (on) controller.sendOscTestMessage(on)
						else if (level) controller.sendOscTestMessage(level + triggerController.getMaxLevelValue())
					} else if (releaseMessage) {
						controller.sendOscTestMessage(releaseMessage)
						releaseMessage = ""
					}
				}
			}
			MuteButton {
				width: parent.width / 2
				muted: triggerController.muted
				target: triggerName
				onClicked: triggerController.toggleMute()
			}
		}
	}  // Column
}

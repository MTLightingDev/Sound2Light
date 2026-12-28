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
            height: parent.height - 40 - details.height - muteButton.height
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
            height: detailsVisible ? 30*6 : 0

			Column {  // ------------------ Frequency and Width - only visible if this is a Bandpass ---------
				width: parent.width
				height: 60
				// ---------------------------- Frequency ----------------------
				NumericInput {
					width: parent.width
					height: 30
					minimumValue: 20
					maximumValue: 22050
					stepSize: 20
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
					value: isBandpass ? triggerController.width * 10 : 0.5
				label: triggerName + " Width"
				help: "Width of the band in octaves"
					onValueChanged: if (Math.abs(triggerController.width - value / 10) > 0.01) triggerController.width = value / 10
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
				value: triggerController.offDelay
				label: triggerName + " Off Delay"
				help: "How long the level must stay below the threshold before the trigger switches off"
				onValueChanged: if (triggerController.offDelay !== value) triggerController.setOffDelay(value)
			}
			// ---------------------------- Max Hold / Decay ----------------------
			NumericInput {
				width: parent.width
				height: 30
				minimumValue: 0.0
				maximumValue: 20
				stepSize: 0.1
				decimals: 2
				suffix: " s"
				textReplacement: (value <= 0.0) ? "Off" : ""
				value: triggerController.maxHold
				label: triggerName + " Decay"
				help: "The longest time the trigger stays on"
				onValueChanged: if (triggerController.maxHold !== value) triggerController.setMaxHold(value)
			}
			// ---------------------------- OSC Settings ----------------------
			DarkButton {
				width: parent.width
				height: 30
				text: (triggerController.oscLabelText !== "") ? triggerController.oscLabelText : "---"
				tooltip: "Choose what " + triggerName + " sends"
				Accessible.name: triggerName + " OSC Message: " + (triggerController.oscLabelText || "none")
				onClicked: controller.openDialog("qrc:/qml/OscMessageDialog.qml", "triggerController", root.triggerController)
            }
		}  // details Column

        // ------------------------------- Mute ---------------------------
        MuteButton {
            id: muteButton
            width: parent.width
            muted: triggerController.muted
            target: triggerName
            onClicked: triggerController.toggleMute()
        }
	}  // Column
}

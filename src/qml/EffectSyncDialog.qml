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

// ------------------ A dialog to choose the effect that is kept on the beat ------------------
// All changes are used at once, and can be undone.
Dialog {
	id: root
	title: "Effect Sync"
	modality: Qt.NonModal

	readonly property int labelWidth: 130

	contentItem: Item {
		implicitWidth: 400
		implicitHeight: 578

		DarkBlueStripedBackground {}
		EscapeToClose { target: root }

		Column {
			anchors.fill: parent
			anchors.margins: 15
			spacing: 8

			GreyText {
				width: parent.width
				wrapMode: Text.WordWrap
				text: "Keeps an effect of an Eos console on the beat. Press Resync on the first beat, when the effect should begin."
			}

			// ----------------------- Effect ----------------------
			Row {
				width: parent.width
				height: 30
				GreyText { width: labelWidth; height: parent.height; verticalAlignment: Text.AlignVCenter; text: "Effect" }
				NumericInput {
					objectName: "syncEffect"
					width: parent.width - labelWidth
					height: parent.height
					label: "Effect"
					help: "Number of the effect at the console"
					decimals: 2
					stepSize: 1
					maximumValue: 9999
					textReplacement: value ? "" + value : "None"
					value: effectSync.effect
					onValueChanged: effectSync.effect = value
				}
			}

			// ----------------------- Speed ----------------------
			Row {
				width: parent.width
				height: 30
				GreyText { width: labelWidth; height: parent.height; verticalAlignment: Text.AlignVCenter; text: "Effect speed" }
				DarkComboBox {
					id: speedBox
					objectName: "syncSpeed"
					property var speeds: effectSync.getSpeeds()
					width: parent.width - labelWidth
					height: parent.height
					Accessible.name: "Effect speed"
					help: "Part of the tempo. For a chase of 8 lights with one light on each beat, choose 1/8."
					model: speeds.map(function(speed) {
						var parts = speed.split("/")
						if (speed === "1/1") return "1/1 (1 cycle per beat)"
						if (parts[1] === "1") return parts[0] + "x (" + parts[0] + " cycles per beat)"
						return speed + " (" + (parts[0] === "1" ? "1 cycle" : parts[0] + " cycles") + " in " + parts[1] + " beats)"
					})
					function update() { currentIndex = speeds.indexOf(effectSync.speed) }
					Component.onCompleted: update()
					onActivated: effectSync.speed = speeds[index]
					Connections {
						target: effectSync
						function onSettingsChanged() { speedBox.update() }
					}
				}
			}
			GreyText {
				id: bpmText
				objectName: "syncBpm"
				x: labelWidth
				function update() {
					var bpm = effectSync.getEffectBpm()
					var beats = Math.round(effectSync.getBeatsPerCycle() * 100) / 100
					text = (bpm > 0 ? controller.getBPM().toFixed(1) + " BPM, effect at " + bpm.toFixed(1) + " BPM" : "No tempo yet")
						 + (beats >= 2 && beats % 1 === 0 ? "\nOne beat for each of " + beats + " lights" : "\n")
				}
				Component.onCompleted: update()
				Timer { interval: 500; running: root.visible; repeat: true; onTriggered: bpmText.update() }
				Connections {
					target: effectSync
					function onSettingsChanged() { bpmText.update() }
				}
			}

			// ----------------------- Restart ----------------------
			Row {
				width: parent.width
				height: 30
				GreyText { width: labelWidth; height: parent.height; verticalAlignment: Text.AlignVCenter; text: "Restart with" }
				DarkComboBox {
					id: restartBox
					objectName: "syncRestart"
					property var values: ["submaster", "channels", "messages", "none"]
					width: parent.width - labelWidth
					height: parent.height
					Accessible.name: "Restart with"
					help: "How the effect is switched off and on again to begin its cycle"
					model: ["Submaster", "Channels", "Own messages", "Nothing (runs in a cue)"]
					function update() { currentIndex = values.indexOf(effectSync.restart) }
					Component.onCompleted: update()
					onActivated: effectSync.restart = values[index]
					Connections {
						target: effectSync
						function onSettingsChanged() { restartBox.update() }
					}
				}
			}
			Item {
				width: parent.width
				height: 64
				GreyText {
					width: labelWidth
					height: 30
					verticalAlignment: Text.AlignVCenter
					text: ({"submaster": "Submaster", "channels": "Channels", "messages": "Messages"})[effectSync.restart] || ""
				}
				NumericInput {
					objectName: "syncSubmaster"
					visible: effectSync.restart === "submaster"
					x: labelWidth
					width: parent.width - labelWidth
					height: 30
					label: "Submaster"
					help: "Record the effect to this submaster. It is set to 0 and back to full."
					maximumValue: 9999
					textReplacement: value ? "" + value : "None"
					value: effectSync.submaster
					onValueChanged: effectSync.submaster = value
				}
				DarkTextField {
					id: channelsField
					objectName: "syncChannels"
					visible: effectSync.restart === "channels"
					x: labelWidth
					width: parent.width - labelWidth
					height: 30
					placeholderText: "1 Thru 4, or Group 5"
					Accessible.name: "Channels"
					onEditingFinished: effectSync.channels = text
				}
				Column {
					visible: effectSync.restart === "messages"
					x: labelWidth
					width: parent.width - labelWidth
					spacing: 4
					DarkTextField {
						id: offField
						objectName: "syncOffMessage"
						width: parent.width
						height: 30
						placeholderText: "Off: /eos/cue/1/2/fire"
						Accessible.name: "Message to switch the effect off"
						onEditingFinished: effectSync.offMessage = text
					}
					DarkTextField {
						id: onField
						objectName: "syncOnMessage"
						width: parent.width
						height: 30
						placeholderText: "On: /eos/cue/1/1/fire"
						Accessible.name: "Message to switch the effect on"
						onEditingFinished: effectSync.onMessage = text
					}
				}
				GreyText {
					visible: effectSync.restart !== "messages"
					y: effectSync.restart === "none" ? 0 : 34
					width: parent.width
					wrapMode: Text.WordWrap
					font.pointSize: 9
					text: effectSync.restart === "none" ? "The cue keeps the effect. Line it up with Earlier and Later, then it stays on the beat."
						: effectSync.restart === "channels" ? "The channels are taken over from their cue."
						: "The effect should only run from this submaster."
				}
				function update() {
					channelsField.text = effectSync.channels
					offField.text = effectSync.offMessage
					onField.text = effectSync.onMessage
				}
				Component.onCompleted: update()
				Connections {
					target: effectSync
					function onSettingsChanged() { channelsField.parent.update() }
				}
			}

			// ----------------------- Timing ----------------------
			Row {
				width: parent.width
				height: 30
				GreyText { width: labelWidth; height: parent.height; verticalAlignment: Text.AlignVCenter; text: "Send earlier by" }
				NumericInput {
					objectName: "syncLeadTime"
					width: parent.width - labelWidth
					height: parent.height
					label: "Send earlier by"
					help: "Makes up for the delay of the console, the network and the lights"
					maximumValue: 500
					suffix: " ms"
					defaultValue: 27
					value: effectSync.leadTime
					onValueChanged: effectSync.leadTime = value
				}
			}

			// ----------------------- Tap button at the console ----------------------
			Row {
				width: parent.width
				height: 30
				GreyText { width: labelWidth; height: parent.height; verticalAlignment: Text.AlignVCenter; text: "Eos tap macro" }
				NumericInput {
					objectName: "syncTapMacro"
					width: parent.width - labelWidth
					height: parent.height
					label: "Eos tap macro"
					help: "An empty macro at the console that taps the tempo and resyncs the effect"
					maximumValue: 99999
					textReplacement: value ? "" + value : "None"
					value: effectSync.tapMacro
					onValueChanged: effectSync.tapMacro = value
				}
			}
			Row {
				width: parent.width
				height: 30
				GreyText { width: labelWidth; height: parent.height; verticalAlignment: Text.AlignVCenter; text: "Button delay" }
				NumericInput {
					objectName: "syncTapDelay"
					width: parent.width - labelWidth
					height: parent.height
					label: "Button delay"
					help: "Time from pressing the button at the console until it arrives here. Increase it if the effect is late after a tap."
					maximumValue: 500
					suffix: " ms"
					defaultValue: 80
					value: effectSync.tapDelay
					onValueChanged: effectSync.tapDelay = value
				}
			}
			GreyText {
				id: tapText
				objectName: "syncTapText"
				property string lastPress: ""
				width: parent.width
				height: 14
				font.pointSize: 9
				text: lastPress ? "Last press received at " + lastPress
					: effectSync.tapMacro ? "No press received yet. Fire macro " + effectSync.tapMacro + " at the console."
					: "Choose an empty macro to tap and resync from the console."
				Connections {
					target: controller
					function onConsoleTapped() { tapText.lastPress = Qt.formatTime(new Date(), "hh:mm:ss") }
				}
			}

			// ----------------------- Buttons ----------------------
			GreyText {
				id: statusText
				objectName: "syncStatus"
				// the output and mute buttons are in the main window:
				property bool outputIsOn: controller.getOscEnabled()
				width: parent.width
				height: 24
				horizontalAlignment: Text.AlignHCenter
				verticalAlignment: Text.AlignVCenter
				text: !outputIsOn ? "The output is off" : controller.bpmMuted ? "The tempo is muted" : effectSync.status
				Connections {
					target: controller
					function onSettingsChanged() { statusText.outputIsOn = controller.getOscEnabled() }
				}
			}
			ResyncButton {
				objectName: "dialogResyncButton"
				width: parent.width
				height: 50
				fontPointSize: 16
				enabled: effectSync.effect > 0
			}
			Row {
				width: parent.width
				height: 30
				spacing: 5
				DarkButton {
					objectName: "syncEarlier"
					width: (parent.width - 10) / 3
					height: parent.height
					text: "Earlier"
					tooltip: "Moves the effect forward by 1/16 of a beat"
					enabled: effectSync.effect > 0 && statusText.outputIsOn
					onClicked: effectSync.shift(1 / 16)
				}
				DarkButton {
					objectName: "syncLater"
					width: (parent.width - 10) / 3
					height: parent.height
					text: "Later"
					tooltip: "Moves the effect back by 1/16 of a beat"
					enabled: effectSync.effect > 0 && statusText.outputIsOn
					onClicked: effectSync.shift(-1 / 16)
				}
				DarkButton {
					objectName: "syncStop"
					width: (parent.width - 10) / 3
					height: parent.height
					text: "Stop Following"
					tooltip: "The effect keeps running at the console"
					enabled: effectSync.active
					onClicked: effectSync.stop()
				}
			}
		}
	}
}

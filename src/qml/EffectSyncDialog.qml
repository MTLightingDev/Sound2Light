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

// ------------------ A dialog to choose the effects that are kept on the beat ------------------
// All changes are used at once, and can be undone.
Dialog {
	id: root
	title: "Effect Sync"
	modality: Qt.NonModal

	readonly property int labelWidth: 130
	property int selected: 0
	// the effect that is shown below the list, null if there is none
	readonly property var effect: effectSync.count > 0 ? effectSync.effects[Math.min(selected, effectSync.count - 1)] : null
	readonly property bool usesMusic: effectSync.automatic && controller.autoBpm

	contentItem: Item {
		implicitWidth: 420
		implicitHeight: 684

		DarkBlueStripedBackground {}
		EscapeToClose { target: root }

		Column {
			anchors.fill: parent
			anchors.margins: 15
			spacing: 8

			// ----------------------- What happens now ----------------------
			Row {
				width: parent.width
				height: 24
				spacing: 8
				Rectangle {
					width: 12
					height: 12
					radius: 6
					anchors.verticalCenter: parent.verticalCenter
					color: effectSync.active ? "lightgreen" : "#777"
				}
				GreyText {
					objectName: "syncStatus"
					height: parent.height
					verticalAlignment: Text.AlignVCenter
					font.pointSize: 13
					color: effectSync.active ? "lightgreen" : "#DDD"
					text: effectSync.status
				}
			}
			ResyncButton {
				objectName: "dialogResyncButton"
				width: parent.width
				height: 44
				text: "Resync"
				fontPointSize: 16
				enabled: effectSync.count > 0
				fontColor: enabled ? "#b5b7ba" : "#777"
			}
			GreyText {
				objectName: "syncHint"
				width: parent.width
				height: 30
				wrapMode: Text.WordWrap
				font.pointSize: 9
				text: root.usesMusic ? "Only needed if the effects begin on the wrong beat: press it on the first beat of a bar."
					: effectSync.automatic ? "Auto BPM is off, so press it on the first beat of a bar. Press it again if the effects are off the beat."
					: "Press it on the first beat of a bar, and again if the effects are off the beat."
			}
			DarkCheckBox {
				id: automaticBox
				objectName: "syncAutomatic"
				width: parent.width
				height: 26
				text: "Sync automatically while Auto BPM is on"
				help: "Finds the beat in the music, starts the effects on it and keeps them there."
				function update() { checked = effectSync.automatic }
				Component.onCompleted: update()
				onClicked: effectSync.automatic = checked
				Connections {
					target: effectSync
					function onSettingsChanged() { automaticBox.update() }
				}
			}

			// ----------------------- List of effects ----------------------
			Rectangle {
				width: parent.width
				height: 104
				color: "#333"
				border.width: 1
				border.color: "#444"
				ScrollView {
					anchors.fill: parent
					anchors.margins: 1
					ListView {
						id: list
						objectName: "syncList"
						clip: true
						model: effectSync.effects
						delegate: Rectangle {
							property var item: modelData
							readonly property bool isSelected: item === root.effect
							width: list.width
							height: 26
							color: isSelected ? "#465a70" : "transparent"
							Accessible.role: Accessible.ListItem
							Accessible.name: nameText.text + ", " + speedText.text + ", " + stateText.text
							Rectangle {
								x: 8
								width: 8
								height: 8
								radius: 4
								anchors.verticalCenter: parent.verticalCenter
								color: item && item.active ? "lightgreen" : "#777"
							}
							GreyText {
								id: nameText
								x: 24
								height: parent.height
								verticalAlignment: Text.AlignVCenter
								text: item && item.effect ? "Effect " + item.effect : "New effect"
							}
							GreyText {
								id: speedText
								x: 130
								height: parent.height
								verticalAlignment: Text.AlignVCenter
								text: !item ? "" : item.speed.slice(-2) === "/1" ? item.speed.split("/")[0] + "x tempo" : item.speed + " tempo"
							}
							GreyText {
								id: stateText
								x: 230
								width: parent.width - x - 8
								height: parent.height
								verticalAlignment: Text.AlignVCenter
								horizontalAlignment: Text.AlignRight
								elide: Text.ElideRight
								text: item ? item.status : ""
							}
							MouseArea {
								anchors.fill: parent
								onClicked: {
									list.forceActiveFocus()  // keeps a text that was just typed
									root.selected = index
								}
							}
						}
					}
				}
				GreyText {
					anchors.fill: parent
					anchors.margins: 10
					visible: effectSync.count === 0
					wrapMode: Text.WordWrap
					horizontalAlignment: Text.AlignHCenter
					verticalAlignment: Text.AlignVCenter
					text: "BPM Target only sends the speed. An effect that is added here also stays on the beat."
				}
			}
			Row {
				width: parent.width
				height: 30
				spacing: 5
				DarkButton {
					objectName: "syncAdd"
					width: (parent.width - 10) / 3
					height: parent.height
					text: "Add Effect"
					onClicked: if (effectSync.addNewEffect()) root.selected = effectSync.count - 1
				}
				DarkButton {
					id: importButton
					objectName: "syncImport"
					property int available: 0
					width: (parent.width - 10) / 3
					height: parent.height
					text: "From BPM Target"
					tooltip: "Adds the effects that already follow the tempo"
					enabled: available > 0
					fontColor: enabled ? "#b5b7ba" : "#777"
					function update() { available = effectSync.addFromMessages(controller.getBPMOscCommands(), true) }
					Component.onCompleted: update()
					Connections {
						target: controller
						function onPresetChanged() { importButton.update() }
					}
					onClicked: {
						var first = effectSync.count
						if (effectSync.addFromMessages(controller.getBPMOscCommands())) root.selected = first
						update()
					}
				}
				DarkButton {
					objectName: "syncRemove"
					width: (parent.width - 10) / 3
					height: parent.height
					text: "Remove"
					enabled: root.effect !== null
					fontColor: enabled ? "#b5b7ba" : "#777"
					onClicked: {
						var index = Math.min(root.selected, effectSync.count - 1)
						effectSync.removeEffect(index)
						root.selected = Math.max(0, Math.min(index, effectSync.count - 1))
					}
				}
			}

			// ----------------------- The selected effect ----------------------
			Item {
				width: parent.width
				height: 240
				Column {
					id: details
					objectName: "syncDetails"
					anchors.fill: parent
					visible: root.effect !== null
					spacing: 6

					Row {
						width: parent.width
						height: 28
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
							value: root.effect ? root.effect.effect : 0
							onValueChanged: if (root.effect) root.effect.effect = value
						}
					}
					Row {
						width: parent.width
						height: 28
						GreyText { width: labelWidth; height: parent.height; verticalAlignment: Text.AlignVCenter; text: "Effect speed" }
						DarkComboBox {
							id: speedBox
							objectName: "syncSpeed"
							property var speeds: ["1/4"]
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
							onActivated: root.effect.speed = speeds[index]
						}
					}
					GreyText {
						id: bpmText
						objectName: "syncBpm"
						x: labelWidth
						height: 28
						font.pointSize: 9
						function update() {
							if (!root.effect) return
							var bpm = root.effect.getEffectBpm()
							var beats = Math.round(root.effect.getBeatsPerCycle() * 100) / 100
							text = (bpm > 0 ? effectSync.getTempo().toFixed(1) + " BPM, effect at " + bpm.toFixed(1) + " BPM" : "No tempo yet")
								 + (beats >= 2 && beats % 1 === 0 ? "\nOne beat for each of " + beats + " lights" : "\n")
						}
						Timer { interval: 500; running: root.visible; repeat: true; onTriggered: bpmText.update() }
					}
					Row {
						width: parent.width
						height: 28
						GreyText { width: labelWidth; height: parent.height; verticalAlignment: Text.AlignVCenter; text: "Started by" }
						DarkComboBox {
							id: restartBox
							objectName: "syncRestart"
							property var values: ["submaster", "channels", "messages", "none"]
							width: parent.width - labelWidth
							height: parent.height
							Accessible.name: "Started by"
							help: "How the effect is switched off and on again to begin on the beat"
							model: ["Submaster", "Channels", "Own messages", "A cue (adjusted by eye)"]
							onActivated: root.effect.restart = values[index]
						}
					}
					Item {
						width: parent.width
						height: 62
						GreyText {
							width: labelWidth
							height: 28
							verticalAlignment: Text.AlignVCenter
							text: root.effect ? ({"submaster": "Submaster", "channels": "Channels", "messages": "Messages"})[root.effect.restart] || "" : ""
						}
						NumericInput {
							objectName: "syncSubmaster"
							visible: root.effect !== null && root.effect.restart === "submaster"
							x: labelWidth
							width: parent.width - labelWidth
							height: 28
							label: "Submaster"
							help: "Record the effect to this submaster. It is set to 0 and back to full."
							maximumValue: 9999
							textReplacement: value ? "" + value : "None"
							value: root.effect ? root.effect.submaster : 0
							onValueChanged: if (root.effect) root.effect.submaster = value
						}
						DarkTextField {
							id: channelsField
							objectName: "syncChannels"
							visible: root.effect !== null && root.effect.restart === "channels"
							x: labelWidth
							width: parent.width - labelWidth
							height: 28
							placeholderText: "1 Thru 4, or Group 5"
							Accessible.name: "Channels"
							onEditingFinished: if (root.effect) root.effect.channels = text
						}
						Column {
							visible: root.effect !== null && root.effect.restart === "messages"
							x: labelWidth
							width: parent.width - labelWidth
							spacing: 4
							DarkTextField {
								id: offField
								objectName: "syncOffMessage"
								width: parent.width
								height: 28
								placeholderText: "Off: /eos/cue/1/2/fire"
								Accessible.name: "Message to switch the effect off"
								onEditingFinished: if (root.effect) root.effect.offMessage = text
							}
							DarkTextField {
								id: onField
								objectName: "syncOnMessage"
								width: parent.width
								height: 28
								placeholderText: "On: /eos/cue/1/1/fire"
								Accessible.name: "Message to switch the effect on"
								onEditingFinished: if (root.effect) root.effect.onMessage = text
							}
						}
						GreyText {
							visible: root.effect !== null && root.effect.restart !== "messages"
							y: root.effect && root.effect.restart === "none" ? 0 : 32
							width: parent.width
							wrapMode: Text.WordWrap
							font.pointSize: 9
							text: !root.effect ? "" : root.effect.restart === "none"
									? "The app can't see where an effect in a cue is. Line it up with Earlier and Later, then it stays there."
								: root.effect.restart === "channels" ? "The channels are taken over from their cue."
								: "The effect should only run from this submaster."
						}
					}
					Row {
						width: parent.width
						height: 28
						GreyText { width: labelWidth; height: parent.height; verticalAlignment: Text.AlignVCenter; text: "Adjust by eye" }
						DarkButton {
							objectName: "syncEarlier"
							width: (parent.width - labelWidth) / 2
							height: parent.height
							text: "Earlier"
							tooltip: "Moves this effect forward by 1/16 of a beat"
							onClicked: root.effect.shift(1 / 16)
						}
						DarkButton {
							objectName: "syncLater"
							width: (parent.width - labelWidth) / 2
							height: parent.height
							text: "Later"
							tooltip: "Moves this effect back by 1/16 of a beat"
							onClicked: root.effect.shift(-1 / 16)
						}
					}
					function update() {
						if (!root.effect) return
						if (speedBox.speeds.length < 2) speedBox.speeds = root.effect.getSpeeds()
						speedBox.currentIndex = speedBox.speeds.indexOf(root.effect.speed)
						restartBox.currentIndex = restartBox.values.indexOf(root.effect.restart)
						channelsField.text = root.effect.channels
						offField.text = root.effect.offMessage
						onField.text = root.effect.onMessage
						bpmText.update()
					}
					Component.onCompleted: update()
					Connections {
						target: effectSync
						function onSettingsChanged() { details.update() }
					}
					Connections {
						target: root
						function onEffectChanged() { details.update() }
					}
				}
			}

			// ----------------------- For all effects ----------------------
			Row {
				width: parent.width
				height: 28
				GreyText { width: labelWidth; height: parent.height; verticalAlignment: Text.AlignVCenter; text: "Correct drift" }
				DarkComboBox {
					id: renewBox
					objectName: "syncRenew"
					property var minutes: [0, 1, 2, 5, 10]
					width: parent.width - labelWidth
					height: parent.height
					Accessible.name: "Correct drift"
					help: "Eos doesn't keep every speed exactly. This starts the effects again when a cycle begins."
					model: ["Never restart the effects", "Restart every minute", "Restart every 2 minutes", "Restart every 5 minutes", "Restart every 10 minutes"]
					function update() { currentIndex = minutes.indexOf(effectSync.renewMinutes) }
					Component.onCompleted: update()
					onActivated: effectSync.renewMinutes = minutes[index]
					Connections {
						target: effectSync
						function onSettingsChanged() { renewBox.update() }
					}
				}
			}
			Row {
				width: parent.width
				height: 28
				GreyText { width: labelWidth; height: parent.height; verticalAlignment: Text.AlignVCenter; text: "Send earlier by" }
				NumericInput {
					objectName: "syncLeadTime"
					width: parent.width - labelWidth
					height: parent.height
					label: "Send earlier by"
					help: "Makes up for the delay of the audio input, the console, the network and the lights. Increase it if the effects are late."
					maximumValue: 500
					suffix: " ms"
					defaultValue: 27
					value: effectSync.leadTime
					onValueChanged: effectSync.leadTime = value
				}
			}
			Row {
				width: parent.width
				height: 30
				spacing: 5
				DarkButton {
					objectName: "syncTapButton"
					width: (parent.width - 5) * 0.62
					height: parent.height
					text: "Tap Button at the Console..."
					tooltip: "Sets the tempo and the first beat from an Eos console"
					onClicked: controller.openDialog("qrc:/qml/TapButtonDialog.qml")
				}
				DarkButton {
					objectName: "syncStop"
					width: (parent.width - 5) * 0.38
					height: parent.height
					text: "Stop Sync"
					tooltip: "The effects keep running at the console. Resync goes on."
					enabled: effectSync.active
					fontColor: enabled ? "#b5b7ba" : "#777"
					onClicked: effectSync.hold()
				}
			}
		}
	}
}

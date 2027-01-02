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

// ------------------ A dialog to use a macro of an Eos console as a tap button ------------------
// All changes are used at once, and can be undone.
Dialog {
	id: root
	title: "Tap Button at the Console"
	modality: Qt.NonModal

	readonly property int labelWidth: 130

	contentItem: Item {
		implicitWidth: 420
		implicitHeight: 512

		DarkBlueStripedBackground {}
		EscapeToClose { target: root }

		Column {
			id: column
			anchors.fill: parent
			anchors.margins: 15
			spacing: 10

			GreyText {
				width: parent.width
				wrapMode: Text.WordWrap
				text: "Press a button at an Eos console to do the same as here:"
			}
			Grid {
				width: parent.width
				columns: 2
				columnSpacing: 10
				rowSpacing: 6
				GreyText { width: labelWidth - 10; color: "lightgreen"; text: "One press" }
				GreyText {
					width: parent.width - labelWidth
					wrapMode: Text.WordWrap
					text: "Resync: this is the first beat of a bar. The tempo stays the same, and Auto BPM stays on."
				}
				GreyText { width: labelWidth - 10; color: "lightgreen"; text: "Several presses" }
				GreyText {
					width: parent.width - labelWidth
					wrapMode: Text.WordWrap
					text: "Tap in time with the music to set the tempo as well. This switches Auto BPM off."
				}
			}
			GreyText {
				width: parent.width
				height: 24
				verticalAlignment: Text.AlignBottom
				font.pointSize: 13
				color: "#DDD"
				text: "Set it up"
			}
			GreyText {
				width: parent.width
				wrapMode: Text.WordWrap
				lineHeight: 1.15
				text: "1. At the console, record an empty macro with a free number.\n"
					+ "2. Enter its number here.\n"
					+ "3. Switch on OSC TX in Setup > System > Show Control > OSC.\n"
					+ "4. Put the macro on a button, for example a direct select, and press it."
			}
			Row {
				width: parent.width
				height: 30
				GreyText { width: labelWidth; height: parent.height; verticalAlignment: Text.AlignVCenter; text: "Macro" }
				NumericInput {
					objectName: "tapMacro"
					width: parent.width - labelWidth
					height: parent.height
					label: "Macro"
					help: "Number of the empty macro at the console"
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
					objectName: "tapDelay"
					width: parent.width - labelWidth
					height: parent.height
					label: "Button delay"
					help: "Time from pressing the button until it arrives here. Increase it if the effects are late after a press."
					maximumValue: 500
					suffix: " ms"
					defaultValue: 80
					value: effectSync.tapDelay
					onValueChanged: effectSync.tapDelay = value
				}
			}
			Row {
				width: parent.width
				height: 34
				spacing: 8
				Rectangle {
					width: 10
					height: 10
					radius: 5
					y: 4
					color: tapText.lastPress ? "lightgreen" : "#777"
				}
				GreyText {
					id: tapText
					objectName: "tapText"
					property string lastPress: ""
					property bool inputIsOn: controller.getOscInputEnabled()
					width: parent.width - 18
					wrapMode: Text.WordWrap
					text: !inputIsOn ? "OSC Input is off in the main window, so presses are ignored."
						: lastPress ? "Last press received at " + lastPress
						: effectSync.tapMacro ? "No press received yet. Fire macro " + effectSync.tapMacro + " at the console."
						: "Enter the number of the macro."
					Connections {
						target: controller
						function onConsoleTapped() { tapText.lastPress = Qt.formatTime(new Date(), "hh:mm:ss") }
					}
					Timer {
						interval: 500
						running: root.visible
						repeat: true
						onTriggered: tapText.inputIsOn = controller.getOscInputEnabled()
					}
				}
			}
			DarkButton {
				objectName: "tapClose"
				width: parent.width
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

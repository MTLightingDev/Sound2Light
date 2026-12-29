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

import "style"  // import all files in style dir

// ----------- Shows which triggers are enabled and lights them up while they are active ------------
// This replaces the graphs if live view is off. It is only drawn again when a trigger changes.
// The show view uses it with large tiles, which also show what is sent and mute the trigger with a click.
Rectangle {
	id: root
	property bool large: false
	property bool outputIsOn: true
	color: "#272727"

	Grid {
		id: tiles
		columns: !root.large ? 6 : width > 480 ? 3 : 2
		readonly property int rowCount: 6 / columns
		anchors.fill: parent
		anchors.margins: 10
		spacing: 10

		Repeater {
			model: [
				{ name: "Bass", trigger: bassController, color: Qt.rgba(1, 0.1, 0.1, 1) },
				{ name: "LoMid", trigger: loMidController, color: Qt.rgba(1, 0.8, 0.1, 1) },
				{ name: "HiMid", trigger: hiMidController, color: Qt.rgba(0.1, 1.0, 0.1, 1) },
				{ name: "High", trigger: highController, color: Qt.rgba(0.1, 0.2, 1, 1) },
				{ name: "Level", trigger: envelopeController, color: Qt.rgba(0.3, 0.35, 0.9, 1) },
				{ name: "Silence", trigger: silenceController, color: Qt.rgba(0.3, 0.35, 0.9, 1) }
			]

			Rectangle {
				id: tile
				objectName: "triggerTile"
				property string name: modelData.name
				readonly property bool muted: modelData.trigger.muted
				property string target
				property alias lit: light.lit
				width: (tiles.width - (tiles.columns - 1) * tiles.spacing) / tiles.columns
				height: (tiles.height - (tiles.rowCount - 1) * tiles.spacing) / tiles.rowCount
				radius: 3
				color: "#333333"
				border.width: root.large ? 2 : 1
				border.color: mouseArea.pressed ? "#DDD" : muted ? "#555" : Qt.lighter(modelData.color, 1.3)

				function updateTarget() {
					var t = modelData.trigger
					var message = t.getOnMessage() || t.getOffMessage() || t.getLevelMessage()
					target = message ? (t.oscLabelText || message) : "Not assigned"
				}
				Component.onCompleted: updateTarget()
				Connections {
					target: modelData.trigger
					function onOscLabelTextChanged() { tile.updateTarget() }
					function onPresetChanged() { tile.updateTarget() }
				}

				Accessible.role: root.large ? Accessible.Button : Accessible.StaticText
				Accessible.name: (root.large ? (muted ? "Unmute " : "Mute ") : "") + name + ", " + target + ", " + stateText.text
				Accessible.onPressAction: if (root.large) modelData.trigger.toggleMute()

				TriggerLight {
					id: light
					triggerController: modelData.trigger
				}

				// a muted trigger sends nothing, so it doesn't light up
				Rectangle {
					anchors.fill: parent
					anchors.margins: tile.border.width
					radius: 2
					color: Qt.lighter(modelData.color, 1.3)
					opacity: tile.lit ? 1 : (tile.muted ? 0 : 0.15)
				}
				Column {
					anchors.centerIn: parent
					width: parent.width
					spacing: 5
					GreyText {
						width: parent.width
						text: tile.name
						font.pointSize: !root.large ? 14 : tile.height > 120 ? 26 : 16
						horizontalAlignment: Text.AlignHCenter
						color: tile.lit ? "#222" : (tile.muted ? "#a5a5a5" : "#DDD")
					}
					GreyText {
						x: 10
						width: parent.width - 20
						visible: root.large
						text: tile.target
						textFormat: Text.PlainText
						elide: Text.ElideRight
						font.pointSize: tile.height > 120 ? 14 : 11
						horizontalAlignment: Text.AlignHCenter
						color: tile.lit ? "#222" : (tile.muted ? "#a5a5a5" : "#DDD")
					}
					GreyText {
						id: stateText
						width: parent.width
						text: tile.muted ? "Muted" : !root.large ? "Enabled" : !root.outputIsOn ? "Output off" : tile.lit ? "On" : "Ready"
						font.pointSize: root.large && tile.height > 120 ? 14 : 10
						horizontalAlignment: Text.AlignHCenter
						color: tile.lit ? "#222" : root.large && (tile.muted || !root.outputIsOn) ? "#FF9A73" : (tile.muted ? "#a5a5a5" : "#b5b7ba")
					}
				}
				MouseArea {
					id: mouseArea
					anchors.fill: parent
					enabled: root.large
					onClicked: modelData.trigger.toggleMute()
				}
			}
		}
	}
}

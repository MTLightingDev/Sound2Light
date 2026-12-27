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
Rectangle {
	id: root
	color: "#272727"

	Row {
		id: tiles
		anchors.fill: parent
		anchors.margins: 10
		anchors.topMargin: 30  // space for the status text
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
				property bool muted: modelData.trigger.getMute()
				property alias lit: light.lit
				width: (tiles.width - 5 * tiles.spacing) / 6
				height: tiles.height
				radius: 3
				color: "#333333"
				border.width: 1
				border.color: muted ? "#555" : Qt.lighter(modelData.color, 1.3)

				TriggerLight {
					id: light
					triggerController: modelData.trigger
				}
				Connections {
					target: modelData.trigger
					function onMuteChanged() { tile.muted = modelData.trigger.getMute() }
				}

				// a muted trigger sends nothing, so it only glows
				Rectangle {
					anchors.fill: parent
					anchors.margins: 1
					radius: 2
					color: Qt.lighter(modelData.color, 1.3)
					opacity: tile.lit ? (tile.muted ? 0.3 : 1) : (tile.muted ? 0 : 0.15)
				}
				Column {
					anchors.centerIn: parent
					width: parent.width
					spacing: 5
					GreyText {
						width: parent.width
						text: tile.name
						font.pointSize: 14
						horizontalAlignment: Text.AlignHCenter
						color: tile.lit && !tile.muted ? "#222" : (tile.muted ? "#888" : "#DDD")
					}
					GreyText {
						width: parent.width
						text: tile.muted ? "Muted" : "Enabled"
						horizontalAlignment: Text.AlignHCenter
						color: tile.lit && !tile.muted ? "#222" : (tile.muted ? "#888" : "#b5b7ba")
					}
				}
			}
		}
	}
}

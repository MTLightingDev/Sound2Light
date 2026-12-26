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
import QtQuick.Controls.Styles 1.4

// ------------- Dark styled Menu Bar (macOS shows its own menu bar instead) -----------------
MenuBar {
	// the height used in the window, 0 if the system shows the menu bar
	readonly property real barHeight: __contentItem.height

	style: MenuBarStyle {
		__isNative: Qt.platform.os === "osx"
		font.pointSize: 9
		background: Rectangle {
			color: "#333"
			implicitHeight: 22
		}
		itemDelegate: Rectangle {
			implicitWidth: label.width + 16
			implicitHeight: 22
			color: styleData.open || styleData.selected ? "#555" : "transparent"
			GreyText {
				id: label
				anchors.centerIn: parent
				font.pointSize: 9
				text: formatMnemonic(styleData.text, styleData.underlineMnemonic)
			}
		}
		menuStyle: MenuStyle {
			font.pointSize: 9
			__backgroundColor: "#333"
			__borderColor: "#666"
			__labelColor: "#ddd"
			__selectedLabelColor: "white"
			__disabledLabelColor: "#777"
			__selectedBackgroundColor: "#555"
			separator: Item {
				implicitHeight: 9
				Rectangle {
					width: parent.width - 2
					height: 1
					x: 1
					anchors.verticalCenter: parent.verticalCenter
					color: "#555"
				}
			}
		}
	}
}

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

// ------------------ Shows if messages are sent to the console, and switches it ------------------
DarkButton {
	id: root
	property bool isOn: controller.getOscEnabled()
	text: isOn ? "Output on" : "Output off"
	fontPointSize: 13
	fontColor: isOn ? "lightgreen" : "#FF9A73"
	highlighted: true
	highlightColor: isOn ? "lightgreen" : "#FF6633"
	tooltip: isOn ? "Messages are sent. Click to stop, this also releases everything that is on."
				  : "Nothing is sent. Click to send messages again."
	onClicked: controller.setOscEnabled(!isOn)
	Connections {
		target: controller
		function onSettingsChanged() { root.isOn = controller.getOscEnabled() }
	}
}

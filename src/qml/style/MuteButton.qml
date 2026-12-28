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

// ---------- Button with a speaker that shows the current state, crossed out if muted ----------
DarkButton {
	id: root
	property bool muted: false
	property string target: ""  // whose messages are muted, for the tooltip and screen readers

	height: 30
	text: ""
	tooltip: muted ? "Muted. Click to send messages again." : "Sending. Click to mute, this also releases what is on."
	Accessible.name: (muted ? "Unmute " : "Mute ") + target
	highlighted: true
	highlightColor: muted ? "#FF6633" : "lightgreen"

	// The images are created from the SVG files next to them:
	// rsvg-convert -w 120 muted.svg -o muted.png
	Image {
		anchors.centerIn: parent
		width: height
		height: parent.height
		mipmap: true
		source: root.muted ? "qrc:/images/muted.png" : "qrc:/images/unmuted.png"
	}
}

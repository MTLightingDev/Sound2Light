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

// ------------- One step of the Get Started window: title, controls and what it has achieved -----------------
Column {
	id: root
	property string title
	property bool done: false
	property string status
	default property alias controls: content.data

	width: parent.width
	spacing: 6

	GreyText {
		width: parent.width
		text: root.title
		font.pointSize: 13
		color: "#e4e6e9"
	}
	Column {
		id: content
		width: parent.width
		spacing: 6
	}
	Item {
		width: parent.width
		height: 32  // two lines, so that nothing moves when the text changes
		Rectangle {
			id: dot
			width: 10
			height: 10
			radius: 5
			y: 3
			color: root.done ? "lightgreen" : "#777"
		}
		GreyText {
			objectName: "stepStatus"
			anchors.left: dot.right
			anchors.leftMargin: 8
			anchors.right: parent.right
			wrapMode: Text.WordWrap
			textFormat: Text.PlainText
			maximumLineCount: 2
			elide: Text.ElideRight
			text: root.status
			color: root.done ? "lightgreen" : "#b5b7ba"
			Accessible.role: Accessible.StaticText
			Accessible.name: root.title + ", " + (root.done ? "done. " : "not done. ") + text
		}
	}
}

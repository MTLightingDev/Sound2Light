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

// ------------------ Moves the synchronized effects to the beat ------------------
DarkButton {
	property bool compact: false  // true if there is only space for a short text

	text: effectSync.count > 0 ? "Resync" : compact ? "Sync..." : "Sync Effects..."
	fontPointSize: compact ? 7 : 10
	highlighted: effectSync.active
	tooltip: effectSync.count > 0
			 ? effectSync.status + ". Click on the first beat of a bar to begin the effects there, or press R."
			 : "Keeps effects of the console on the beat. Click to choose them."
	Accessible.name: effectSync.count > 0 ? "Resync effects. " + effectSync.status : "Sync effects"
	// like a tap, it counts when the button goes down and not when it is released:
	onPressedChanged: if (pressed) controller.resync()
	Accessible.onPressAction: controller.resync()
}

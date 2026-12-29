// Copyright (c) 2016 Electronic Theatre Controls, Inc., http://www.etcconnect.com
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

import QtQuick 2.15

import "style"  // import all files in style dir

// ------------------ Visual preview of a BandpassTrigger ------------------
Item {
	id: root
	property QtObject bandpassController
	property string triggerName: ""
	property color color: "darkblue"
	// a muted trigger sends nothing, so it doesn't light up
	readonly property bool lit: bandpassController.active && !bandpassController.muted

	// something of this band is being dragged
	readonly property bool dragged: thresholdMouseArea.pressed || freqMouseArea.pressed || leftHandle.pressed || rightHandle.pressed
	onDraggedChanged: {
		controller.setDragging(dragged)  // a single step for undo
		if (dragged) touched()
	}
	signal touched()

	// ----------------------------  Visuals ----------------------

	// ----------- Area of the Bandpass -------
	Rectangle {
		id: area
		color: root.color
		height: parent.height * bandpassController.getThreshold()
		y: parent.height - height
		width: parent.width * bandpassController.getWidth()
		// midFreqNormalized is the position of the mid frequency in the scaled spectrum in the range 0...1
		x: parent.width * bandpassController.getMidFreqNormalized() - (width / 2)
		opacity: root.lit ? 0.4: 0.15

		function update() {
			height = parent.height * bandpassController.getThreshold()
			width = parent.width * bandpassController.getWidth()
			x = parent.width * bandpassController.getMidFreqNormalized() - (width / 2)
		}
	}
	Connections {
		// update bandpass area when a parameter changes:
		target: bandpassController
		function onParameterChanged() { area.update() }
	}

	onWidthChanged: area.update()
	onHeightChanged: area.update()

	// ---------- Line at the top -------------
	Rectangle {
		id: marker
		property bool active: false
        color: root.lit ? "#FFFFFF" : "#95979A"
		height: 2
		width: area.width
		y: area.y
		x: area.x
	}


	// ------------------------ Interaction ---------------------------

	// ------- Top area that allows dragging in each direction ----
	TouchArea {
		property real startPosY: 0.0
		property real initialThreshold: 0.0
		property real startPosX: 0.0
		property real initialMidFreq: 0.0
		id: thresholdMouseArea
		width: area.width
		height: Math.min(area.height, 25)
		x: area.x
		y: area.y
		Rectangle {
			anchors.fill: parent
			color: Qt.rgba(1, 1, 1, 0.15)
		}

		onTouchDown: {
			startPosY = touch.sceneY
			initialThreshold = bandpassController.getThreshold()
			startPosX = touch.sceneX
			initialMidFreq = bandpassController.getMidFreqNormalized()
		}

		onTouchMove: {
			var thresholdChange = (startPosY - touch.sceneY) / root.height
			var newThreshold = Math.max(0.05, Math.min(initialThreshold + thresholdChange, 1.0))
			bandpassController.setThreshold(newThreshold)
			var freqChange = (touch.sceneX - startPosX) / root.width
			var newFreq = Math.max(0.0, Math.min(initialMidFreq + freqChange, 1.0))
			bandpassController.setMidFreqNormalized(newFreq)
		}
	}

	// ------- Bottom area that allows dragging horizontally only but also changing width ------
	TouchArea {
		property real lastX: 0.0
		property real lastTouchDistanceX: 0.0
		property real lastTouchDistanceY: 0.0
		property bool leftSide: false
		property real acurateMidFreq: 0.0
		id: freqMouseArea
		width: area.width
		height: Math.max(area.height - 25, 0)
		x: area.x
		y: area.y + 25
		maximumTouchPoints: 2

		onTouchDown: {
			lastX = touch.sceneX
			// midFreq is a rounded value in bandpassController
			// acurateMidFreq contains the real calculated midFreq:
			acurateMidFreq = bandpassController.getMidFreqNormalized()
			// check if touch is on left or right side of midFreq:
			var touchPosInSpectrum = root.mapFromItem(null, touch.sceneX, touch.sceneY)
			leftSide = touchPosInSpectrum.x < (acurateMidFreq * root.width)
		}

		onSecondTouchDown: {
			lastTouchDistanceX = Math.abs(firstTouch.sceneX - secondTouch.sceneX)
			lastTouchDistanceY = Math.abs(firstTouch.sceneY - secondTouch.sceneY)
		}

		onTouchMove: {
			// deltaX is the amount of pixel the touch moved since last event:
			var deltaX = touch.sceneX - lastX
			lastX = touch.sceneX

			if (secondTouch) {
				// a second touch exists, this is a resize gesture
				// calculate change in distance of both touches in each direction:
				var touchDistanceX = Math.abs(firstTouch.sceneX - secondTouch.sceneX)
				var distanceChangeX = touchDistanceX - lastTouchDistanceX
				lastTouchDistanceX = touchDistanceX
				var touchDistanceY = Math.abs(firstTouch.sceneY - secondTouch.sceneY)
				var distanceChangeY = touchDistanceY - lastTouchDistanceY
				lastTouchDistanceY = touchDistanceY

				if (touchDistanceX > touchDistanceY) {
					// horizontal pinch -> change width:
					// calculate new width:
					var newWidth = bandpassController.getWidth() + (distanceChangeX / root.width)
					// limit the width value:
					newWidth = Math.max(0.05, Math.min(newWidth, 1.0))
					bandpassController.setWidth(newWidth)
				} else {
					// vertical pinch -> change threshold:
					// calculate new threshold:
					var newThreshold = bandpassController.getThreshold() + (distanceChangeY / root.height)
					// limit the value:
					newThreshold = Math.max(0.05, Math.min(newThreshold, 1.0))
					bandpassController.setThreshold(newThreshold)
				}

			} else if (controller.controlIsPressed()) {
				// CTRL is pressed, width will be changed
				// if the touch is on the left of the bandpass the width must increase in that direction:
				var touchPosInSpectrum = root.mapFromItem(null, touch.sceneX, touch.sceneY)
				if (leftSide) deltaX *= -1
				// calculate new width:
				var newWidth = bandpassController.getWidth() + (deltaX / root.width) * 2
				// limit the width value:
				newWidth = Math.max(0.05, Math.min(newWidth, 1.0))
				bandpassController.setWidth(newWidth)

			} else {
				// this is a normal drag, midFreq will be changed
				acurateMidFreq += (deltaX / root.width)
				bandpassController.setMidFreqNormalized(acurateMidFreq)
			}
		}
	}

	// ------- Handles at the sides that change the width ------
	component WidthHandle: TouchArea {
		id: handle
		property bool isLeft
		property real grabOffset: 0  // distance between the finger and the edge
		width: 12
		height: Math.max(area.height, 25)
		x: isLeft ? area.x : area.x + area.width - width
		y: root.height - height

		function edgeAt(touch) { return root.mapFromItem(null, touch.sceneX, touch.sceneY).x }

		onTouchDown: grabOffset = (isLeft ? area.x : area.x + area.width) - edgeAt(touch)
		onTouchMove: {
			// the frequency stays, so the other side moves as well:
			var middle = bandpassController.getMidFreqNormalized() * root.width
			var distance = (edgeAt(touch) + grabOffset - middle) * (isLeft ? -1 : 1)
			bandpassController.setWidth(Math.max(0.05, Math.min(distance * 2 / root.width, 1.0)))
		}

		Rectangle {
			width: 3
			height: Math.min(24, parent.height - 6)
			radius: 1.5
			anchors.verticalCenter: parent.verticalCenter
			x: handle.isLeft ? 3 : parent.width - width - 3
			color: handle.pressed || hover.containsMouse ? "white" : "#b5b7ba"
			opacity: handle.pressed || hover.containsMouse ? 1 : 0.6
		}
		MouseArea {
			id: hover
			anchors.fill: parent
			acceptedButtons: Qt.NoButton
			hoverEnabled: true
			cursorShape: Qt.SizeHorCursor
		}
	}
	WidthHandle { id: leftHandle; objectName: "leftHandle"; isLeft: true }
	WidthHandle { id: rightHandle; objectName: "rightHandle"; isLeft: false }

	// ------- Values, visible while dragging ------
	Rectangle {
		objectName: "bandValues"
		visible: root.dragged
		width: valuesText.width + 16
		height: valuesText.height + 8
		radius: 4
		color: "#e0222222"
		border.color: "#888"
		x: Math.max(0, Math.min(area.x + (area.width - width) / 2, root.width - width))
		// above the band if there is space:
		y: area.y > height + 4 ? area.y - height - 4 : area.y + 30
		GreyText {
			id: valuesText
			anchors.centerIn: parent
			color: "white"
			text: root.triggerName + ":  " + bandpassController.midFreq + " Hz,  width " + (bandpassController.width * 10).toFixed(1)
					+ ",  threshold " + Math.round(bandpassController.threshold * 100) + " %"
		}
	}
}

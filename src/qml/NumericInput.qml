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
import QtQuick.Window 2.2

import "style"  // Used to import styled NumBlockButton

// -------------- A QML Component For Numeric Input -------------
// - Can be used as a drop-in replacement for SpinBox
// - A click starts editing: type a number, or change it with the arrow keys, the mouse wheel or the buttons.
//   The wheel does nothing before that, so scrolling can't change a value by accident.
// - A touch or a long press opens a keypad, a double click sets the default value.

Item {
	id: root

	// ------------------------- Public Properties ------------------
	property real value: 0.0
	property int decimals: 0
	property real minimumValue: 0.0
	property real maximumValue: 100.0
	property real stepSize: Math.pow(10, -decimals)
	property real stepFactor: 0  // if set a step is at least this part of the value, i.e. 0.05 for 5 %
	property bool steps: true  // false if the value should only change once, i.e. because it interrupts a connection
	property var defaultValue  // set by a double click, if defined
	property string suffix: ""
	property string prefix: ""
	property string label: ""  // name for screen readers
	property string help: ""  // tooltip
	property string textReplacement: ""  // if set it replaces the displayed number and pre- and suffix

	// ------------------------- Private Properties ------------------
	readonly property bool editing: editor.activeFocus

	QtObject {
		id: priv
		property bool justClosed: false
	}


	// ------------------------ Label + Background -------------------

	Text {
		id: displayedText
		anchors.fill: parent
		anchors.rightMargin: 10
        font.pointSize: 10
		verticalAlignment: Text.AlignVCenter
		horizontalAlignment: Text.AlignRight
		color: root.enabled ? "#b5b7ba" : "#555"

		visible: !root.editing
		text: textReplacement ? textReplacement : prefix + value.toFixed(decimals) + suffix
	}

	// background and border:
	Rectangle {
		anchors.fill: parent
		z: -1
		color: "#333333"
		border.width: 1
		border.color: numBlockWindow.visible || root.editing ? "lightblue" : "#444"
	}


	// ------------------------- Setter --------------------------

	function setValueFromString(str) {
		var val = parseFloat(str)
		if (isNaN(val)) val = 0.0
		val = Math.max(minimumValue, Math.min(val, maximumValue))
		val = Math.round(val * Math.pow(10, decimals)) / Math.pow(10, decimals)
		controller.setPropertyWithoutChangingBindings(this, "value", val)
	}


	// ------------------------- Editing --------------------------

	// The text is applied with Enter, or when something else is clicked. Escape restores it.
	TextInput {
		id: editor
		readonly property bool isNumberEditor: true  // see MainController::eventFilter()
		property string shownText  // to know if it was changed
		anchors.fill: parent
		anchors.leftMargin: root.steps ? stepButtonWidth + 2 : 4
		anchors.rightMargin: root.steps ? stepButtonWidth + 2 : 10
		// not visible: false, because then it couldn't get the focus
		opacity: activeFocus ? 1 : 0
		enabled: root.enabled
		activeFocusOnTab: true
		clip: true
		font.pointSize: 10
		color: "white"
		selectionColor: "#4a6a8a"
		selectedTextColor: "white"
		verticalAlignment: Text.AlignVCenter
		horizontalAlignment: root.steps ? Text.AlignHCenter : Text.AlignRight
		inputMethodHints: Qt.ImhFormattedNumbersOnly
		validator: RegExpValidator { regExp: root.decimals > 0 ? /[0-9]*[.,]?[0-9]*/ : /[0-9]*/ }
		Accessible.role: Accessible.EditableText
		Accessible.name: root.label

		function show() {
			shownText = root.value.toFixed(root.decimals)
			text = shownText
			selectAll()
		}
		function apply() {
			if (text !== shownText && text !== "") root.setValueFromString(text.replace(",", "."))
			show()
		}
		onActiveFocusChanged: activeFocus ? show() : apply()

		// these keys are shortcuts otherwise:
		Keys.onShortcutOverride: event.accepted = [Qt.Key_Return, Qt.Key_Enter, Qt.Key_Escape].indexOf(event.key) >= 0
		Keys.onReturnPressed: { apply(); root.stopEditing() }
		Keys.onEnterPressed: { apply(); root.stopEditing() }
		Keys.onEscapePressed: { show(); root.stopEditing() }
		Keys.onUpPressed: root.step(1)
		Keys.onDownPressed: root.step(-1)
	}
	onValueChanged: if (editing && editor.text === editor.shownText) editor.show()  // i.e. undone

	readonly property int stepButtonWidth: 26

	function edit() {
		editor.forceActiveFocus()
		editor.show()
	}

	function stopEditing() {
		editor.focus = false
	}

	// changes the value by a number of steps, up or down
	function step(count) {
		if (!steps || !enabled) return
		editor.apply()
		var size = Math.max(stepSize, value * stepFactor)
		setValueFromString(value + count * size)
		if (editing) editor.show()
	}

	function resetValue() {
		if (defaultValue === undefined || !enabled) return
		setValueFromString(defaultValue)
		editor.show()
	}


	// ------------------------ NumBlock Handling ----------------------

    function openKeypad() {
        if (!root.enabled) return
        if (priv.justClosed) return

        // ------------------ Set Preferred Local Coordinates -------------------
        // preffered horizontal position is centered above the middle of the NumericInput:
        var preferredLocalX = (root.width / 2) - (numBlockWidth / 2)
        // if NumericInput is in the lower half of the window, show the input above
        var prefferedLocalY = -numBlockHeight
        // if NumericInput is in the upper half of the window, show the input below
        if (root.mapToItem(null, 0, 0).y < (Window.height / 2)) {
            prefferedLocalY = root.height
        }

        // ---------- Translate Local Coordinates to Screen Coordiantes -----------
        var windowCoords = root.mapToItem(null, preferredLocalX, prefferedLocalY)
        var windowGeometry = controller.getWindowGeometryOfItem(root)
        var screenX = windowGeometry.x + windowCoords.x
        var screenY = windowGeometry.y + windowCoords.y


        // --------------- Check bounds to be visible ----------------
        screenX = Math.max(0, Math.min(Screen.desktopAvailableWidth - numBlockWidth, screenX))
        screenY = Math.max(0, Math.min(Screen.desktopAvailableHeight - numBlockHeight, screenY))


        // -------------------- Show Window -------------------
        numBlockWindow.x = screenX
        numBlockWindow.y = screenY

        numBlockWindow.show()
        numBlockWindow.requestActivate();
        // workaround for sizing bug on OS X:
        numBlockWindow.width = numBlockWidth
        numBlockWindow.height = numBlockHeight
    }

	Accessible.role: Accessible.Button
	Accessible.name: label + ": " + displayedText.text
	Accessible.onPressAction: edit()

	MouseArea {
		property bool isTouch: false
		property real wheelAngle: 0  // touchpads send many small movements
		anchors.fill: parent
		cursorShape: root.enabled ? Qt.IBeamCursor : Qt.ArrowCursor

		onPressed: isTouch = mouse.source !== Qt.MouseEventNotSynthesized
		onClicked: {
			if (isTouch) openKeypad()
			else if (!root.editing) edit()
			else editor.cursorPosition = editor.positionAt(mouse.x - editor.x)
		}
		onDoubleClicked: if (!isTouch) root.defaultValue !== undefined ? resetValue() : editor.selectAll()
		onPressAndHold: openKeypad()
		onWheel: {
			// without focus the event goes on, i.e. to scroll a list:
			wheel.accepted = root.editing && root.steps
			if (!wheel.accepted) return
			wheelAngle += wheel.angleDelta.y
			var count = wheelAngle > 0 ? Math.floor(wheelAngle / 120) : Math.ceil(wheelAngle / 120)
			if (count === 0) return
			wheelAngle -= count * 120
			step(count)
		}
	}
	Repeater {
		model: root.editing && root.steps ? [-1, 1] : []
		Rectangle {
			objectName: modelData < 0 ? "stepDown" : "stepUp"
			x: modelData < 0 ? 1 : root.width - width - 1
			y: 1
			width: stepButtonWidth
			height: root.height - 2
			color: stepArea.pressed ? "#555" : "#444"
			Text {
				anchors.centerIn: parent
				text: modelData < 0 ? "\u2212" : "+"
				font.pointSize: 12
				color: "#e4e6e9"
			}
			MouseArea {
				id: stepArea
				anchors.fill: parent
				onPressed: { root.step(modelData); repeatTimer.interval = 400; repeatTimer.restart() }
				onDoubleClicked: root.step(modelData)  // the second of two quick clicks
				Timer {
					id: repeatTimer
					repeat: true
					running: false
					onTriggered: {
						if (!stepArea.pressed) { stop(); return }
						interval = 80
						root.step(modelData)
					}
				}
			}
			Accessible.role: Accessible.Button
			Accessible.name: (modelData < 0 ? "Decrease " : "Increase ") + root.label
			Accessible.onPressAction: root.step(modelData)
		}
	}
	HelpTip { text: root.editing ? "" : root.help }

	// ------------------------ NumBlock Window ------------------------

    property real numBlockWidth: 50*3 + 2  // 1px border * 2
    property real numBlockHeight: 50*5 + 30 + 2  // 1px border * 2

	Window {
		id: numBlockWindow
        minimumWidth: numBlockWidth
        minimumHeight: numBlockHeight
		maximumWidth: numBlockWidth
		maximumHeight: numBlockHeight
		width: numBlockWidth
		height: numBlockHeight
		flags: Qt.platform.os == "osx" ? Qt.FramelessWindowHint : Qt.Popup
        modality: Qt.platform.os == "osx" ? Qt.ApplicationModal : Qt.NonModal

		Timer {
			// Resets the justClosed flag after a short time
			id: justClosedResetTimer
			interval: 100
			repeat: false
			running: false
			onTriggered: priv.justClosed = false
		}

		onActiveChanged: {
			// close NumBlock window when it loses focus:
			if (!activeFocusItem) {
				// set justClosed flag to prevent open the popup again by the same widget
				priv.justClosed = true
				justClosedResetTimer.start()
				close()
			}
		}

		// Background and border:
		Rectangle {
			anchors.fill: parent
			color: "#444"
			border.width: 1
			border.color: "#aaa"
		}

		// NumBlock:
		Loader {
			id: contentLoader
			active: numBlockWindow.visible
			anchors.fill: parent
			anchors.margins: 1  // 1px border
			sourceComponent: numBlockComponent
			focus: true
		}
	}

	// ------------------------ NumBlock Component ------------------------

	Component {
		id: numBlockComponent

		Column {
			id: numBlock
			width: 50*3
			height: 50*5 + 30

			// Button input is stored as a string in rawNumber
			// this string will in the end be parsed by parseFloat() in setValueFromString() (see above)
			property string rawNumber: ""

			// ---------------- Top Number Label ------------
			Text {
				width: parent.width - 10
				height: 30
				font.pointSize: 12
				verticalAlignment: Text.AlignVCenter
				horizontalAlignment: Text.AlignRight
				text: rawNumber ? (root.prefix + rawNumber + root.suffix) : displayedText.text
				color: rawNumber ? "#b5b7ba" : "#666"
				font.italic: !rawNumber
			}
			// ---------------- Grid with Digits ------------
			Grid {
				columns: 3

				NumBlockButton {
					width: 50; height: 50; onClicked: rawNumber += text
					text: "7"; id: digit7
				}
				NumBlockButton {
					width: 50; height: 50; onClicked: rawNumber += text
					text: "8"; id: digit8
				}
				NumBlockButton {
					width: 50; height: 50; onClicked: rawNumber += text
					text: "9"; id: digit9
				}
				NumBlockButton {
					width: 50; height: 50; onClicked: rawNumber += text
					text: "4"; id: digit4
				}
				NumBlockButton {
					width: 50; height: 50; onClicked: rawNumber += text
					text: "5"; id: digit5
				}
				NumBlockButton {
					width: 50; height: 50; onClicked: rawNumber += text
					text: "6"; id: digit6
				}
				NumBlockButton {
					width: 50; height: 50; onClicked: rawNumber += text
					text: "1"; id: digit1
				}
				NumBlockButton {
					width: 50; height: 50; onClicked: rawNumber += text
					text: "2"; id: digit2
				}
				NumBlockButton {
					width: 50; height: 50; onClicked: rawNumber += text
					text: "3"; id: digit3
				}
				NumBlockButton {
					id: backspaceButton
					width: 50; height: 50
					onClicked: {
						rawNumber = rawNumber.slice(0, rawNumber.length - 1)
					}
					bold: false
					text: "<-"
				}
				NumBlockButton {
					width: 50; height: 50; onClicked: rawNumber += text
					text: "0"; id: digit0
				}
				NumBlockButton {  // only visible if decimals are allowed
					id: dotButton
					visible: root.decimals > 0
					width: 50; height: 50
					onClicked: {
						if (rawNumber.indexOf(".") <= 0 && root.decimals > 0) rawNumber += "."
					}
					text: "."
				}
				Item {  // Placeholder if no decimals allowed
					visible: root.decimals <= 0
					width: 50; height: 50
				}
			}  // Grid

			// --------------- Esc + Enter Button ------------
			Row {
				width: 50*3
				height: 50
				NumBlockButton {
					id: escButton
					width: 50
					height: 50
					bold: false
					text: "Esc"

					onClicked: {
						numBlockWindow.close()
					}
				}
				NumBlockButton {
					id: enterButton
					width: 100
					height: 50
					bold: false
					text: "Enter"

					onClicked: {
						if (rawNumber !== "") {
							root.setValueFromString(rawNumber)
							rawNumber = ""
						}
						numBlockWindow.close()
					}
				}
			}  // Row Esc + Enter

			// -------------------- Keyboard Handling ---------------
			focus: true
			Keys.onDigit0Pressed: digit0.simulatePress()
			Keys.onDigit1Pressed: digit1.simulatePress()
			Keys.onDigit2Pressed: digit2.simulatePress()
			Keys.onDigit3Pressed: digit3.simulatePress()
			Keys.onDigit4Pressed: digit4.simulatePress()
			Keys.onDigit5Pressed: digit5.simulatePress()
			Keys.onDigit6Pressed: digit6.simulatePress()
			Keys.onDigit7Pressed: digit7.simulatePress()
			Keys.onDigit8Pressed: digit8.simulatePress()
			Keys.onDigit9Pressed: digit9.simulatePress()
			Keys.onEscapePressed: escButton.simulatePress()
			Keys.onEnterPressed: enterButton.simulatePress()
			Keys.onReturnPressed: enterButton.simulatePress()
			Keys.onPressed: {
				if (event.key === Qt.Key_Backspace) {
					backspaceButton.simulatePress()
				} else if (event.key === Qt.Key_Period || event.key === Qt.Key_Comma) {
					dotButton.simulatePress()
				}
			}

		}  // Column numBlock
	}  // Component numBlockComponent

}

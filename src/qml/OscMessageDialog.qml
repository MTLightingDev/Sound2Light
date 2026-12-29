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

import QtQuick 2.5
import QtQuick.Controls 1.4
import QtQuick.Window 2.2

import "style"  // import all files in style dir

// ----------- A window to configure the OSC messages of a trigger ---------
// It opens beside the trigger and stays open. The main window can be used meanwhile, and opening it for another trigger
// switches to that one. Nothing is changed before "Apply" is clicked.
Window {
	id: root
	title: (trigger ? trigger.triggerName : "Trigger") + " sends"
	// a tool window stays in front of the main window, but not in front of other apps:
	flags: Qt.Tool | Qt.WindowTitleHint | Qt.WindowSystemMenuHint | Qt.WindowCloseButtonHint
	width: 400
	height: 340
	minimumWidth: 360
	minimumHeight: 340

	property Item trigger  // the TriggerSettings item
	readonly property QtObject triggerController: trigger ? trigger.triggerController : null

	// The form can't tell if it was edited, so its messages are compared with the ones it had at first.
	// (the binding is updated with every control of the form that is used in getMessages())
	readonly property string form: readForm()
	property string savedForm
	readonly property bool changed: form !== savedForm

	// the state of the trigger that is shown, to notice changes from outside, i.e. another preset:
	property string storedMessages
	property string shownConsole
	property bool storing: false

	property bool asking: false  // true while the user has to decide what happens to the changes
	property Item nextTrigger  // opened after the decision, null to close the window

	property point autoPosition  // to know if the user moved the window
	property bool wasPlaced: false

	// called by MainController::openDialog()
	function open() {
		load(trigger)
		place()
		show()
		raise()
		requestActivate()
	}

	// called by MainController::openDialog() if this window is already open
	function request(target) {
		raise()
		requestActivate()
		finishTyping()
		if (target === trigger) {
			asking = false
		} else if (changed) {
			nextTrigger = target
			asking = true
		} else {
			load(target)
			place()
		}
	}

	function requestClose() {
		finishTyping()
		if (changed) {
			nextTrigger = null
			asking = true
		} else {
			finish()
		}
	}

	function finish() {
		visible = false
		controller.dialogIsClosed(root)
	}

	function answer(apply) {
		asking = false
		if (apply) store()
		if (nextTrigger) {
			load(nextTrigger)
			place()
		} else {
			finish()
		}
	}

	// a number is only part of the form when its input field loses the focus
	function finishTyping() { content.forceActiveFocus() }

	function readForm() {
		try {
			return JSON.stringify(mainArea.item.getMessages())
		} catch (error) {
			return ""  // the form is just being replaced
		}
	}

	function readStored() {
		var t = triggerController
		return JSON.stringify([t.getOnMessage(), t.getOffMessage(), t.getLevelMessage(), t.getMinLevelValue(), t.getMaxLevelValue()])
	}

	// shows the stored messages of the trigger
	function load(target) {
		asking = false
		mainArea.source = ""  // the form reads the messages when it is created
		trigger = target
		storedMessages = readStored()
		shownConsole = controller.getConsoleType()
		mainArea.source = mainArea.getSource(shownConsole)
		savedForm = readForm()
	}

	// writes the messages of the form to the trigger
	function store() {
		var messages = mainArea.item.getMessages()
		storing = true
		triggerController.setOscMessages(messages["on"], messages["off"], messages["level"], messages["levelMin"], messages["levelMax"], messages["shortText"])
		storing = false
		savedForm = readForm()
		storedMessages = readStored()
		refresh()
	}

	// follows changes from outside, but never replaces what the user is entering
	function refresh() {
		if (storing || changed || asking || !visible || !trigger) return
		if (readStored() !== storedMessages || controller.getConsoleType() !== shownConsole) load(trigger)
	}

	// moves the window beside the trigger, unless the user moved it somewhere else
	function place() {
		if (wasPlaced && (Math.abs(x - autoPosition.x) > 2 || Math.abs(y - autoPosition.y) > 2)) return
		autoPosition = controller.getPositionBeside(trigger, trigger.sendsItem, width, height)
		x = autoPosition.x
		y = autoPosition.y
		wasPlaced = true
	}

	onClosing: {
		finishTyping()
		if (changed) {
			close.accepted = false
			requestClose()
		} else {
			controller.dialogIsClosed(root)
		}
	}

	Connections {
		target: root.triggerController
		function onPresetChanged() { root.refresh() }
		function onOscLabelTextChanged() { root.refresh() }
	}
	Connections {
		target: controller
		function onSettingsChanged() { root.refresh() }
	}

	Action {
		shortcut: "Escape"
		onTriggered: root.asking ? root.asking = false : root.requestClose()
	}

	Item {
		id: content
		anchors.fill: parent

		DarkBlueStripedBackground {}

		// ------------------------------- Name of the Trigger ------------------------------
		Rectangle {
			id: header
			width: parent.width
			height: 34
			color: "#333"
			Rectangle {
				anchors.fill: parent
				color: root.trigger ? root.trigger.color : "transparent"
				opacity: 0.3
			}
			GreyText {
				x: 20
				height: parent.height
				verticalAlignment: Text.AlignVCenter
				text: root.trigger ? root.trigger.triggerName : ""
				font.pointSize: 12
				color: "#e4e6e9"
			}
			GreyText {
				objectName: "changedText"
				anchors.right: parent.right
				anchors.rightMargin: 20
				height: parent.height
				verticalAlignment: Text.AlignVCenter
				visible: root.changed
				text: "Not applied yet"
				color: "#ffa060"
			}
		}

		// --------------------- Message Type and Settings Area -----------------
		Loader {
			// This loader loads the corresponding QML file for the console type:
			id: mainArea
			anchors.top: header.bottom
			anchors.bottom: buttons.top
			x: 10
			width: parent.width - 20
			enabled: !root.asking
			opacity: enabled ? 1 : 0.4
			onStatusChanged: if (status === Loader.Error) controller.showLoadingError(source)
			property alias triggerController: root.triggerController  // used by the form

			function getSource(consoleType) {
				var name = {"Eos": "Eos", "EOS": "Eos", "Cobalt 7.3+": "Cobalt", "Cobalt 7.2": "CobaltOld",
						"ColorSource": "ColorSource", "Hog 4": "Hog4"}[consoleType]
				return name ? "qrc:/qml/OscMessages" + name + "Area.qml" : ""
			}
		}

		// --------------------- Test, Close and Apply -----------------
		Row {
			id: buttons
			anchors.bottom: parent.bottom
			anchors.bottomMargin: 10
			x: 10
			width: parent.width - 20
			height: 30
			spacing: width * 0.05
			visible: !root.asking
			DarkButton {
				property string releaseMessage  // belongs to the message sent last, the form may be changed until then
				width: parent.width * 0.3
				height: parent.height
				text: "Test"
				tooltip: "Sends what is entered here while you hold the button, even if the output is off"
				onPressedChanged: {
					if (pressed) {
						var messages = mainArea.item.getMessages()
						var level = messages["level"]
						releaseMessage = messages["off"] || (level ? level + messages["levelMin"] : "")
						if (messages["on"]) controller.sendOscTestMessage(messages["on"])
						else if (level) controller.sendOscTestMessage(level + messages["levelMax"])
					} else if (releaseMessage) {
						controller.sendOscTestMessage(releaseMessage)
						releaseMessage = ""
					}
				}
			}
			DarkButton {
				width: parent.width * 0.3
				height: parent.height
				text: "Close"
				onClicked: root.requestClose()
			}
			DarkButton {
				width: parent.width * 0.3
				height: parent.height
				text: "Apply"
				tooltip: root.trigger ? root.trigger.triggerName + " sends this from now on" : ""
				onClicked: {
					root.finishTyping()
					if (root.changed) root.store()
				}
			}
		}

		// --------------------- Question before Changes are lost -----------------
		Rectangle {
			objectName: "question"
			anchors.bottom: parent.bottom
			width: parent.width
			height: 90
			visible: root.asking
			color: "#333"
			border.color: "#ffa060"
			GreyText {
				width: parent.width
				height: 44
				horizontalAlignment: Text.AlignHCenter
				verticalAlignment: Text.AlignVCenter
				text: "Apply the changes to " + (root.trigger ? root.trigger.triggerName : "") + "?"
				color: "#e4e6e9"
			}
			Row {
				x: 10
				y: 50
				width: parent.width - 20
				height: 30
				spacing: width * 0.05
				DarkButton {
					width: parent.width * 0.3
					height: parent.height
					text: "Keep editing"
					onClicked: root.asking = false
				}
				DarkButton {
					width: parent.width * 0.3
					height: parent.height
					text: "Discard"
					onClicked: root.answer(false)
				}
				DarkButton {
					objectName: "applyAnswer"
					width: parent.width * 0.3
					height: parent.height
					text: "Apply"
					onClicked: root.answer(true)
				}
			}
		}
	}
}

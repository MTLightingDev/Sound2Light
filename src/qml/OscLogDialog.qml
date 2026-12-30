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
import QtQuick.Controls.Styles 1.4
import QtQuick.Dialogs 1.2

import "style"  // import all files in style dir

// --------------------- A dialog to show the OSC log / monitor -------------
Dialog {
	id: root
	title: "OSC Monitor"
	modality: Qt.NonModal  // to use the triggers and see what they send
	onVisibleChanged: messageLog.active = visible
	Component.onDestruction: messageLog.active = false

	contentItem: Item {
		implicitWidth: 700
		implicitHeight: 500

		Component.onCompleted: {
			// initialize the controls:
			logIncomingCheckbox.checked = controller.getOscLogIncomingIsEnabled()
			logOutgoingCheckbox.checked = controller.getOscLogOutgoingIsEnabled()
			foldCheckbox.checked = messageLog.folded
			sourceCombo.currentIndex = Math.max(0, sourceCombo.model.indexOf(messageLog.source))
			searchField.text = messageLog.search
		}

		DarkBlueStripedBackground {}
		EscapeToClose { target: root }

		// ---------------------- What is recorded and shown -----------

		Row {
			id: recordRow
			anchors { left: parent.left; right: parent.right; top: parent.top; margins: 10 }
			height: 30
			DarkCheckBox {
				id: logIncomingCheckbox
				width: parent.width / 3
				height: 30
				onClicked: controller.enableOscLogging(logIncomingCheckbox.checked, logOutgoingCheckbox.checked)
				text: "Incoming Messages"
				textColor: "#88d"
				help: "Records messages from the console and from remote controls."
			}
			DarkCheckBox {
				id: logOutgoingCheckbox
				width: parent.width / 3
				height: 30
				onClicked: controller.enableOscLogging(logIncomingCheckbox.checked, logOutgoingCheckbox.checked)
				text: "Outgoing Messages"
				help: "Records messages that are sent."
			}
			DarkCheckBox {
				id: foldCheckbox
				objectName: "monitorFold"
				width: parent.width / 3
				height: 30
				onClicked: messageLog.folded = checked
				text: "Fold Level Messages"
				help: "Shows the fast level messages of a trigger as one line with the latest value."
			}
		}

		Row {
			id: filterRow
			anchors { left: parent.left; right: parent.right; top: recordRow.bottom; margins: 10; topMargin: 5 }
			height: 30
			spacing: 10
			DarkComboBox {
				id: sourceCombo
				objectName: "monitorSource"
				width: 160
				height: 30
				model: ["All messages"].concat(messageLog.getSources())
				onActivated: messageLog.source = index > 0 ? textAt(index) : ""
				help: "Shows only the messages of one trigger, or of another source."
			}
			DarkTextField {
				id: searchField
				objectName: "monitorSearch"
				width: parent.width - 170
				height: 30
				placeholderText: "Search messages"
				onTextChanged: messageLog.search = text
			}
		}

		// --------------- ListView with Log -------------

		ScrollView {
			id: scrollView
			anchors { left: parent.left; right: parent.right; top: filterRow.bottom; bottom: buttonRow.top; margins: 10 }
			horizontalScrollBarPolicy: Qt.ScrollBarAlwaysOff
			visible: messageLog.count > 0
			ListView {
				id: logList
				objectName: "monitorList"
				model: messageLog
				clip: true
				verticalLayoutDirection: ListView.BottomToTop

				delegate: Item {
					width: logList.width
					height: messageText.contentHeight + 3
					Text {
						width: 62
						text: time
						color: "#777"
						font.pointSize: 10
					}
					Text {
						x: 66
						width: 68
						text: source
						color: incoming ? "#88d" : "lightgreen"
						elide: Text.ElideRight
						font.pointSize: 10
					}
					Text {
						id: messageText
						x: 138
						width: parent.width - x - repeatsText.width - 10
						wrapMode: Text.Wrap
						textFormat: Text.PlainText
						text: message
						color: incoming ? "#88d" : "#aaa"
						font.pointSize: 10
					}
					Text {
						id: repeatsText
						anchors.right: parent.right
						anchors.rightMargin: 6
						text: repeats > 1 ? repeats + "x" : ""
						color: "#777"
						font.pointSize: 10
					}
				}  // end delegate

				// follow new messages, but stay where the user is reading older ones:
				property bool follow: true
				Connections {
					target: messageLog
					function onRowsAboutToBeInserted() { logList.follow = logList.atYEnd || logList.count === 0 }
					function onRowsInserted() { if (logList.follow) Qt.callLater(logList.positionViewAtBeginning) }
				}
				onCountChanged: {
					// emit contentYChanged signal, otherwise scrollbar position will be wrong
					contentYChanged()
				}
			}  // end ListView
		}  // end ScrollView

		CenterLabel {
			objectName: "monitorEmpty"
			text: messageLog.source || messageLog.search ? "No messages match the filter" : "No Messages"
			visible: messageLog.count === 0
		}

		// -------------------------- Buttons -------------------------

		Row {
			id: buttonRow
			anchors { left: parent.left; right: parent.right; bottom: parent.bottom; margins: 10 }
			height: 30
			spacing: 10
			DarkButton {
				objectName: "monitorPause"
				width: 160
				height: 30
				text: !messageLog.paused ? "Pause"
					: messageLog.waiting > 0 ? "Resume (" + (messageLog.waiting < 1000 ? messageLog.waiting : "1000+") + " new)" : "Resume"
				highlighted: messageLog.paused
				onClicked: messageLog.paused = !messageLog.paused
			}
			DarkButton {
				width: 90
				height: 30
				text: "Clear"
				onClicked: messageLog.clear()
			}
			DarkButton {
				objectName: "monitorCopy"
				width: 90
				height: 30
				text: "Copy"
				enabled: messageLog.count > 0
				fontColor: enabled ? "#b5b7ba" : "#777"
				onClicked: messageLog.copy()
			}
			DarkButton {
				width: 90
				height: 30
				text: "Save..."
				enabled: messageLog.count > 0
				fontColor: enabled ? "#b5b7ba" : "#777"
				onClicked: controller.saveOscLog()
			}
			DarkButton {
				width: parent.width - 470
				height: 30
				text: "Close"
				onClicked: {
					root.close()
					controller.dialogIsClosed(root)
				}
			}
		}
	}
}

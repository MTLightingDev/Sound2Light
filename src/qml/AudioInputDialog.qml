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

// --------------------- A dialog to choose the audio input -------------
Dialog {
	id: root
	title: "Audio Input"
	modality: Qt.platform.os == "osx" ? Qt.NonModal : Qt.ApplicationModal

	// update the list when the dialog becomes visible because it could have changed:
	onVisibleChanged: {
		if (visible) {
			inputList.model = []
			inputList.model = controller.getAvailableInputs()
		}
	}

	contentItem: Item {
		implicitWidth: 340
		implicitHeight: 360

		DarkBlueStripedBackground {}
		EscapeToClose { target: root }

		Column {
			anchors.margins: 10
			anchors.fill: parent
			spacing: 10

			GreyText {
				id: status
				width: parent.width
				height: 20
				verticalAlignment: Text.AlignVCenter
				text: inputList.count ? "Click the input to listen to:" : "No audio input found"
			}

			ExclusiveGroup { id: inputListGroup }
			ScrollView {
				width: parent.width
				height: parent.height - status.height - okButton.height - 2 * parent.spacing
				ListView {
					id: inputList
					objectName: "inputList"
					model: controller.getAvailableInputs()
					delegate: RadioButton {
						id: inputButton
						height: 30
						width: inputList.width
						text: modelData
						Component.onCompleted: checked = (modelData === controller.getActiveInputName())

						exclusiveGroup: inputListGroup
						onClicked: {
							checked = true
							if (modelData && modelData !== controller.getActiveInputName()) {
								controller.setInputByName(modelData)
							}
						}
						style: RadioButtonStyle {
							label: GreyText {
								text: control.text
							}
						}
						Connections {
							target: controller
							function onInputChanged() { if (modelData === controller.getActiveInputName()) inputButton.checked = true }
						}
					}
				}
			}

			DarkButton {
				id: okButton
				width: parent.width
				height: 40
				text: "OK"
				onClicked: {
					root.close()
					controller.dialogIsClosed(root)
				}
			}
		}
	}
}

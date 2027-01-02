// Copyright (c) 2027 Proactive LLC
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

// ------------ The licenses of the included software, opened from About and from the Help menu ------------
Dialog {
	id: dialog
	title: withOwnLicense ? "Licenses" : "Third-Party & Open Source Licenses"

	// true in the Help menu: first the license of Sound2Light itself
	property bool withOwnLicense: false

	contentItem: Item {
		implicitWidth: 700
		implicitHeight: 540

		DarkBlueStripedBackground {}
		EscapeToClose { target: dialog }

		TextArea {
			objectName: "licenseText"
			anchors { left: parent.left; right: parent.right; top: parent.top; bottom: closeButton.top; margins: 15 }
			readOnly: true
			textFormat: TextEdit.RichText
			wrapMode: TextEdit.Wrap
			font.pointSize: 10
			text: dialog.withOwnLicense
				? "<h1>Sound2Light license</h1>" + controller.getOwnLicense()
					+ "<hr><h1>Third-party and open source licenses</h1>" + controller.getThirdPartyLicenses()
				: controller.getThirdPartyLicenses()
			style: TextAreaStyle {
				textColor: "#b5b7ba"
				backgroundColor: "#222"
			}
		}

		DarkButton {
			id: closeButton
			anchors { horizontalCenter: parent.horizontalCenter; bottom: parent.bottom; margins: 15 }
			width: 120
			height: 40
			text: "Close"
			onClicked: {
				dialog.close()
				controller.dialogIsClosed(dialog)
			}
		}
	}
}

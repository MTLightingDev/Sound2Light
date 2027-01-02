// Copyright (c) 2016 Electronic Theatre Controls, Inc., http://www.etcconnect.com
// Copyright (c) 2025 Proactive LLC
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
import QtQuick.Dialogs 1.2

import "style"  // import all files in style dir
import "links.js" as Links

// ---------------------------- About Dialog ----------------------
Dialog {
	id: dialog
	title: "About Sound2Light"

	contentItem: Item {
		implicitWidth: 600
		implicitHeight: 520

		DarkBlueStripedBackground {}
		EscapeToClose { target: dialog }

		// ------------------------ Top Area with Text and Logo ----------------
		Column {
			anchors.margins: 20
			anchors.fill: parent

			Row {
				width: parent.width
				height: parent.height - 30 - 2*40

				// ------------------------ Left Area with Text --------------------
				Column {
					id: textArea
					height: parent.height
					width: parent.width - logoArea.width

					GreyText {
						width: parent.width
						height: 40
						font.pointSize: 14
						text: "Sound2Light"
					}
					GreyText {
						width: parent.width
						height: 20
						text: controller.getVersionLine()
					}
					GreyText {
						objectName: "buildLines"
						width: parent.width
						height: 40
						visible: text !== ""  // a release only shows its version
						text: controller.getBuildLines()
					}
					Item { width: 1; height: 10 }
					GreyText {
						width: parent.width - 20
						height: parent.height - 110
						fontSizeMode: Text.Fit  // the text is longer with some fonts
						minimumPointSize: 6
						wrapMode: Text.WordWrap
						verticalAlignment: Text.AlignTop
						text: "Turns live audio into OSC messages for lighting consoles.\n\n"
							+ "Independently maintained continuation of the original Sound2Light by ETCLabs, "
							+ "created by Tim Henning and Hendrik Noeller.\n\n"
							+ controller.getOwnCopyright() + "\n\n"
							+ "Unofficial software, not made or supported by ETC."
					}
				}

				// ------------------------- Icon on the right ---------------------
				Item {
					id: logoArea
					height: parent.height
					width: 200
					Image {
						source: "qrc:/images/icons/icon.png"
						smooth: true
						mipmap: true
						width: 200
						height: 200
						anchors.centerIn: parent
						MouseArea {
							anchors.fill: parent
							cursorShape: Qt.PointingHandCursor
							onClicked: Qt.openUrlExternally(Links.WEBSITE)
						}
					}
				}
			}

			// ------------------------------- Links ---------------------------
			Row {
				width: parent.width
				height: 30
				LinkText {
					height: parent.height
					width: parent.width / 2
					text: "www.Sound2Light.app"
					url: Links.WEBSITE
				}
				LinkText {
					height: parent.height
					width: parent.width / 2
					text: "GitHub Repository"
					url: Links.REPOSITORY
				}
			}
			// The LGPL requires the notice about Qt, because this window shows a copyright notice. It is in that window.
			DarkButton {
				height: 40
				width: 330
				anchors.horizontalCenter: parent.horizontalCenter
				text: "View Third-Party && Open Source Licenses"
				onClicked: controller.openDialog("qrc:/qml/LicensesDialog.qml", "withOwnLicense", false)
			}

			// ------------------------------ OK Button ------------------------
			DarkButton {
				height: 40
				width: parent.width * 0.2
				anchors.horizontalCenter: parent.horizontalCenter
				text: "OK"
				onClicked: {
					dialog.close()
					controller.dialogIsClosed(dialog)
				}
			}
		}
	}
}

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
import QtQuick.Controls 1.4
import Qt.labs.folderlistmodel 2.1

import "style"  // import all files in style dir

// ------------------ The view for running a show ------------------
// It has no thresholds and bands, so they can't be moved by accident. It is only drawn again when something changes.
Item {
	id: root
	property string error  // why the last preset could not be loaded

	// ------------------------------ Presets ------------------------------
	Item {
		id: presets
		x: 10
		y: 10
		width: Math.max(110, Math.min(260, parent.width * 0.22))
		height: parent.height - 20

		FolderListModel {
			id: presetsModel
			folder: "file:" + controller.getPresetDirectory()
			nameFilters: ["*.s2l"]
			showDirs: false
			sortField: FolderListModel.Name
		}
		GreyText {
			id: presetsTitle
			width: parent.width
			height: 24
			text: "Presets"
			font.pointSize: 12
			horizontalAlignment: Text.AlignHCenter
		}
		ScrollView {
			anchors.top: presetsTitle.bottom
			anchors.bottom: errorText.top
			width: parent.width
			ListView {
				objectName: "showPresets"
				model: presetsModel
				clip: true
				delegate: DarkButton {
					id: presetButton
					objectName: "show preset " + fileBaseName
					readonly property bool hidden: fileBaseName === "autosave"  // see PresetsDialog.qml
					width: ListView.view.width
					height: hidden ? 0 : 54
					visible: !hidden
					text: fileBaseName
					fontPointSize: 13
					tooltip: "Load " + fileBaseName
					highlightColor: controller.presetChangedButNotSaved ? "lightblue" : "lightgreen"
					onClicked: {
						controller.loadPreset(filePath)
						root.error = controller.isLoadedPreset(filePath) ? "" : fileBaseName + " could not be loaded"
					}
					function update() { highlighted = controller.isLoadedPreset(filePath) }
					Component.onCompleted: update()
					Connections {
						target: controller
						function onPresetNameChanged() { presetButton.update() }
					}
				}
			}
		}
		GreyText {
			anchors.top: presetsTitle.bottom
			width: parent.width
			height: 54
			visible: presetsModel.count === 0
			text: "No presets yet"
			horizontalAlignment: Text.AlignHCenter
			verticalAlignment: Text.AlignVCenter
		}
		GreyText {
			id: errorText
			anchors.bottom: parent.bottom
			width: parent.width
			height: root.error ? 50 : 0
			visible: root.error
			text: root.error
			textFormat: Text.PlainText
			wrapMode: Text.Wrap
			elide: Text.ElideRight
			color: "#ffa060"
			horizontalAlignment: Text.AlignHCenter
			verticalAlignment: Text.AlignVCenter
		}
	}

	// ------------------------------ Triggers ------------------------------
	TriggerStatusView {
		objectName: "showTiles"
		anchors.left: presets.right
		anchors.right: parent.right
		anchors.top: parent.top
		anchors.bottom: bottomRow.top
		color: "transparent"
		large: true
		outputIsOn: outputButton.isOn
	}

	// ------------------------------ Tempo and Output ------------------------------
	Item {
		id: bottomRow
		anchors.left: presets.right
		anchors.leftMargin: 10
		anchors.right: parent.right
		anchors.rightMargin: 10
		anchors.bottom: parent.bottom
		anchors.bottomMargin: 10
		height: Math.max(90, Math.min(150, parent.height * 0.22))

		DarkButton {
			id: tapButton
			objectName: "tapButton"
			property string tempo
			property string source
			width: (parent.width - 10) * (resyncButton.visible ? 0.45 : 0.6)
			height: parent.height
			text: ""
			tooltip: "Click in time with the music. This switches Auto BPM off."
			Accessible.name: "Tap tempo, " + (tempo ? tempo + " BPM" : "no tempo")
			onClicked: {
				controller.triggerBeat()
				refresh()
			}
			function refresh() {
				tempo = controller.getBPM() > 0 ? controller.getBPM().toFixed(1) : ""
				source = controller.bpmMuted ? "Muted" : controller.autoBpm ? "Auto BPM" : tempo ? "Manual" : ""
			}
			Component.onCompleted: refresh()
			Timer {
				interval: 1000
				running: true
				repeat: true
				onTriggered: tapButton.refresh()
			}
			Connections {
				target: controller
				function onUndoChanged() { Qt.callLater(tapButton.refresh) }  // shows an undone tempo at once
				function onAutoBpmChanged() { tapButton.refresh() }
				function onBpmMuteChanged() { tapButton.refresh() }
			}
			GreyText {
				x: parent.width * 0.08
				anchors.verticalCenter: parent.verticalCenter
				text: "Tap"
				font.pointSize: 30
				color: "#DDD"
			}
			Column {
				anchors.right: parent.right
				anchors.rightMargin: parent.width * 0.08
				anchors.verticalCenter: parent.verticalCenter
				GreyText {
					anchors.right: parent.right
					text: tapButton.tempo || "-"
					font.pointSize: 30
				}
				GreyText {
					anchors.right: parent.right
					text: tapButton.source
					font.pointSize: 11
					color: controller.bpmMuted ? "#FF9A73" : "#b5b7ba"
				}
			}
		}
		ResyncButton {
			id: resyncButton
			objectName: "showResyncButton"
			visible: effectSync.effect > 0
			anchors.left: tapButton.right
			anchors.leftMargin: 10
			width: visible ? parent.width * 0.2 : 0
			height: parent.height
			fontPointSize: 18
		}
		// tapping switches it off, so this is the way back
		DarkButton {
			objectName: "autoBpmButton"
			anchors.left: resyncButton.visible ? resyncButton.right : tapButton.right
			anchors.leftMargin: 10
			anchors.right: parent.right
			height: 34
			text: controller.autoBpm ? "Auto BPM on" : "Auto BPM off"
			highlighted: controller.autoBpm
			tooltip: "Finds the tempo in the music and sends it"
			onClicked: controller.autoBpm = !controller.autoBpm
		}
		OutputButton {
			id: outputButton
			objectName: "showOutputButton"
			anchors.left: resyncButton.visible ? resyncButton.right : tapButton.right
			anchors.leftMargin: 10
			anchors.right: parent.right
			anchors.bottom: parent.bottom
			height: parent.height - 38
			fontPointSize: 20
		}
	}
}

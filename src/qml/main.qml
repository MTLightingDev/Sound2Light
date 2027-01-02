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
import QtQuick.Layouts 1.2

import "style"  // import all files in style dir

// -------------------- This is the main application window. ----------------
ApplicationWindow {
    id: window
    visible: true
    width: minimalMode ? 160 : 1200
    height: minimalMode ? 200 + mainMenuBar.barHeight : 800
    minimumWidth:  160
    minimumHeight: 200 + mainMenuBar.barHeight

    title: qsTr("Sound2Light")

    // the minimal mode property, as an alias from the bpm settings where it is manipulated
    property alias minimalMode: spectrumWithControls.minimalMode

    menuBar: MainMenuBar { id: mainMenuBar }

    Action {
        id: tapAction
        enabled: !mainMenuBar.menuIsOpen
        text: "Tap Tempo"
        shortcut: "Return"
        onTriggered: controller.triggerBeat()
    }

    Action {
        id: bpmToggleAction
        enabled: !mainMenuBar.menuIsOpen
        text: controller.autoBpm ? "Disable BPM" : "Enable BPM"
        shortcut: "Ctrl+B"  // the Command key on macOS
        onTriggered: controller.autoBpm = !controller.autoBpm
    }

    Action {
        id: resyncAction
        enabled: !mainMenuBar.menuIsOpen && effectSync.count > 0
        text: "Resync Effects"
        shortcut: "R"
        onTriggered: controller.resync()
    }

    DarkBlueStripedBackground {}

    // -------------------------- Top Bar ---------------------------
    TopBar {
        id: topBar
        visible: !minimalMode
        width: parent.width
        height: minimalMode ? 0 : 44
    }

    // -------------------------- Show View ---------------------------
    Loader {
        anchors.top: topBar.bottom
        anchors.bottom: parent.bottom
        width: parent.width
        active: controller.showView
        source: "qrc:/qml/ShowView.qml"
        onStatusChanged: if (status === Loader.Error) controller.showLoadingError(source)
    }
    Connections {
        target: controller
        function onLiveViewChanged() {
            if (controller.showView) spectrumWithControls.minimalMode = false
            else Qt.callLater(triggerSettingsArea.updateHeight)
        }
    }

    // -------------------------- SplitView ---------------------------
    DarkSplitView {
        id: splitView
        visible: !controller.showView
        anchors.top: topBar.bottom
        anchors.bottom: parent.bottom
        width: parent.width
        orientation: Qt.Vertical
        // the position of the handle is remembered, but only if the user moved it:
        onResizingChanged: if (!resizing && !minimalMode && !controller.showView) controller.triggerAreaHeight = triggerSettingsArea.height

        // -------------------------- Top Area with Spectrum ---------------------------
        SpectrumWithControls {
            id: spectrumWithControls
            Layout.fillHeight: true
            Layout.minimumHeight: minimalMode ? 200 : 300
        }

        // -------------------------- Bottom Area with Trigger Settings ---------------------------
        TriggerSettingsArea {
            id: triggerSettingsArea
            visible: !minimalMode
            Layout.minimumHeight: minimalMode ? 0 : detailsVisible ? 346 : 280
            height: 400
            // Uses the height chosen by the user as soon as there is enough space for it.
            // Called later, because several of these values can change together.
            function updateHeight() {
                if (minimalMode || controller.showView || splitView.resizing) return
                height = Math.max(Layout.minimumHeight, Math.min(controller.triggerAreaHeight, splitView.height - 320))  // 300 for the graphs, 20 for the handle
            }
            Component.onCompleted: Qt.callLater(updateHeight)
            onDetailsVisibleChanged: Qt.callLater(updateHeight)
            Connections {
                target: splitView
                function onHeightChanged() { Qt.callLater(triggerSettingsArea.updateHeight) }
            }
        }
    }
}

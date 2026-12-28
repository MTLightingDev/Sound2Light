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

import "style"  // import all files in style dir

// ----------------------- Buttons and Legend displayed left of the TriggerSettings ---------------
Column {
	id: root
	readonly property bool detailsVisible: controller.triggerValuesVisible
	readonly property var triggers: [bassController, loMidController, hiMidController, highController, envelopeController, silenceController]
	readonly property bool allMuted: triggers.every(function(trigger) { return trigger.muted })

	// ------------------------- Buttons for all Triggers --------------------
	DarkButton {
		width: parent.width
		height: 30
		text: detailsVisible ? "Hide values" : "Show all values"
		tooltip: "Frequency, width and times of all triggers"
		onClicked: controller.triggerValuesVisible = !detailsVisible
	}
	DarkButton {
		width: parent.width
		height: 30
		text: allMuted ? "Unmute all" : "Mute all"
		tooltip: allMuted ? "All triggers send messages again" : "Mutes the six triggers and releases what is on. The tempo is still sent."
		onClicked: {
			var mute = !allMuted  // changes with the first trigger
			triggers.forEach(function(trigger) { trigger.setMute(mute) })
		}
	}
	DarkCheckBox {
		id: oscInputCheckbox
		width: parent.width - 10
		height: 30
		x: 7
		checked: controller.getOscInputEnabled()
		onClicked: controller.setOscInputEnabled(checked)
		text: "OSC Input"
		help: "Obeys remote control commands from the console"
		Connections {
			target: controller
			function onSettingsChanged() { oscInputCheckbox.checked = controller.getOscInputEnabled() }
		}
    }

	Item {  // spacer
		width: parent.width
        height: parent.height - details.height - 30*3 - 44 - 30
	}

	// ----------------------- Legend Labels ---------------------
	Column {
		id: details
		visible: detailsVisible
		width: parent.width
        height: detailsVisible ? 30*5 : 0  // 5 labels with 30px height each
		CenterLabel {
			text: "Frequency"
		}
		CenterLabel {
			text: "Width [Oct.]"
		}
		CenterLabel {
			text: "On Delay"
		}
		CenterLabel {
			text: "Off Delay"
		}
		CenterLabel {
			text: "Max on time"
		}
	}
    CenterLabel {
        height: 44
        text: "Sends"
    }
    CenterLabel {
        text: "Test and Mute"
    }
}

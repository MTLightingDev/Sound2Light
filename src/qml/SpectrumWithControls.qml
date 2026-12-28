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

Row {

    // A property alias to reach the minimal mode from the bpm settings through to the main.qml
    property alias minimalMode: bpmSettings.minimalMode

    // ------------------------------ BPM Detection ----------------------------------
    BPMSettings {
        id: bpmSettings
        width: minimalMode ? parent.width : parent.width / 7
        height: parent.height
    }

    Column {
        id: graphsColumn
        visible: !minimalMode
        width: parent.width - controls.width - bpmSettings.width
        height: parent.height

        // ------------------------------------ WavePlot ---------------------------------
        Column {
            id: wavePlot
            width: parent.width
            visible: controller.waveformVisible && controller.liveView
            height: visible ? 80 : 0


            // -------------------------------- Wave Plot --------------------------------
            WavePlot {
                width: parent.width
                height: parent.height - divider.height
            }

            // --------------------------------- Divider ---------------------------------
            Rectangle {
                id: divider
                width: parent.width
                height: 5
                color: "#333333"
            }
        }


        // -------------------------- SpectrumPlot or Trigger Status -----------------------
        Item {
            width: parent.width
            height: parent.height - wavePlot.height
            SpectrumPlot {
                anchors.fill: parent
                visible: controller.liveView
            }
            Loader {
                anchors.fill: parent
                active: !controller.liveView
                source: "TriggerStatusView.qml"
            }
        }
    }

	// -------------------------- Right Area with Sliders and Buttons ----------
	Column {
		id: controls
        visible: !minimalMode
        width: 80 * 2
		height: parent.height

		// ------------------------- Gain and Compressor Sliders ---------------------
		Row {
			width: parent.width
            height: parent.height - 30*4
			// -------------------------- Gain
			Column {
				width: 80
				height: parent.height
				SliderWithIndicator {
					id: fftGainSlider
					width: parent.width
					height: parent.height - 40
					orientation: Qt.Vertical
					minimumValue: 0.5
					maximumValue: 5
					value: controller.getFftGain()
					showIndicator: false
					Accessible.name: "Gain"
					help: controller.agcEnabled ? "Set by Auto Gain" : "Level of the input"
					onValueChanged: if (pressed) controller.setFftGain(value)
					enabled: !controller.agcEnabled
				}
				GreyText {
					text: fftGainSlider.value.toFixed(1) + "x\nGain"
					width: parent.width
					height: 40
					font.pointSize: 10
					horizontalAlignment: Text.AlignHCenter
					verticalAlignment: Text.AlignVCenter
				}
				// update gain value once a second when AGC is enabled, or continuously with live view:
				Timer {
					interval: 1000
					running: controller.agcEnabled && !controller.liveView
					repeat: true
					onTriggered: fftGainSlider.value = controller.getFftGain()
				}
				Connections {
					target: controller
					function onDisplayUpdate() { if (controller.agcEnabled) fftGainSlider.value = controller.getFftGain() }
					function onGainChanged() { fftGainSlider.value = controller.getFftGain() }
				}
			}
			// -------------------------- Compressor
			Column {
				width: 80
				height: parent.height
				SliderWithIndicator {
					id: fftCompressionSlider
					width: parent.width
					height: parent.height - 40
					orientation: Qt.Vertical
					minimumValue: 0.2
					maximumValue: 3
					value: controller.getFftCompression()
					showIndicator: false
					Accessible.name: "Compressor"
					help: "Higher values lift the quiet parts. 1.0 has no effect."
					onValueChanged: if (pressed) controller.setFftCompression(value)
				}
				GreyText {
					text: fftCompressionSlider.value.toFixed(1) + "\nCompressor"
					width: parent.width
					height: 40
					font.pointSize: 10
					fontSizeMode: Text.HorizontalFit  // the label is wider than its column with some fonts
					minimumPointSize: 6
					horizontalAlignment: Text.AlignHCenter
					verticalAlignment: Text.AlignVCenter
				}
				Connections {
					target: controller
					function onCompressionChanged() { fftCompressionSlider.value = controller.getFftCompression() }
				}
			}
		}  // Row Gain and Compressor Sliders end

        // ----------------------------- dB + AGC + LowSolo + Live View Checkbox -----------------------
		DarkCheckBox {
			id: agcCheckbox
			width: parent.width - 12
			height: 30
			x: 12
			checked: controller.agcEnabled
			onCheckedChanged: if (checked !== controller.agcEnabled) controller.setAgcEnabled(checked)
			text: "Auto Gain"
			help: "Adjusts the gain to the loudness of the music"

				Connections {
					target: controller
					function onAgcEnabledChanged() { agcCheckbox.checked = controller.agcEnabled }
				}
		}
		DarkCheckBox {
			id: dbCheckbox
			width: parent.width - 12
			height: 30
			x: 12
			checked: controller.decibelConversion
			onCheckedChanged: if (checked !== controller.decibelConversion) controller.setDecibelConversion(checked)
			text: "Convert to dB"
			help: "Makes quiet details easier to see"

			Connections {
				target: controller
				function onDecibelConversionChanged() { dbCheckbox.checked = controller.decibelConversion }
			}
		}
        DarkCheckBox {
            id: lowSoloCheckbox
            width: parent.width - 12
            height: 30
            x: 12
            checked: controller.lowSoloMode
            onCheckedChanged: if (checked !== controller.lowSoloMode) controller.setLowSoloMode(checked)
            text: "Lowest band wins"
            help: "Only one band is active at a time. Bass comes first, then LoMid, HiMid and High."

            Connections {
                target: controller
                function onLowSoloModeChanged() { lowSoloCheckbox.checked = controller.lowSoloMode }
            }
        }
		DarkCheckBox {
			id: liveViewCheckbox
			width: parent.width - 12
			height: 30
			x: 12
			checked: controller.liveView
			onCheckedChanged: if (checked !== controller.liveView) controller.liveView = checked
			text: "Live View"
			help: "Shows the graphs and levels. Switch it off to save processing power."

			Connections {
				target: controller
				function onLiveViewChanged() { liveViewCheckbox.checked = controller.liveView }
			}
		}
	}  // Right area column end
}

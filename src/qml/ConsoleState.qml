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

// ------------- Describes the console connection in words, always up to date -----------------
Item {
	id: root
	visible: false

	property bool useTcp
	property bool connected
	property string text
	property string details

	function update() {
		useTcp = controller.getUseTcp()
		connected = controller.isConnected()
		// with UDP nobody knows if the console is listening:
		text = controller.getConsoleType() + (!useTcp ? ": UDP, not confirmed" : connected ? " connected" : " not connected")
		details = controller.getOscIpAddress() + (useTcp
				? ", TCP port " + controller.getOscTcpPort()
				: ", UDP Tx " + controller.getOscUdpTxPort() + ", Rx " + controller.getOscUdpRxPort())
	}
	Component.onCompleted: update()
	Connections {
		target: controller
		function onSettingsChanged() { root.update() }
		function onIsConnectedChanged() { root.update() }
		function onUseTcpChanged() { root.update() }
		function onAddressChanged() { root.update() }
	}
}

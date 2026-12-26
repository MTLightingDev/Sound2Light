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

// OSC over the network: UDP in both directions, both TCP framings, reconnecting
#include "TestApp.h"

#include <QTcpServer>

class TestOsc : public QObject
{
	Q_OBJECT

	std::unique_ptr<TestApp> m_app;
	QTcpServer m_server;
	QTcpSocket* m_console = nullptr;
	QStringList m_received;

	static QByteArray packet(char name, quint32 value)
	{
		QByteArray data("/a\0\0,i\0\0", 8);
		data[1] = name;
		for (int shift = 24; shift >= 0; shift -= 8) data += char(value >> shift);
		return data;
	}

	static QByteArray frame(bool slip, const QByteArray& packet)
	{
		if (!slip) return QByteArray("\0\0\0", 3) + char(packet.size()) + packet;
		QByteArray result("\xc0", 1);
		for (char ch : packet) {
			if (ch == '\xc0') result += QByteArray("\xdb\xdc", 2);
			else if (ch == '\xdb') result += QByteArray("\xdb\xdd", 2);
			else result += ch;
		}
		return result + '\xc0';
	}

	static QString text(char name, quint32 value) { return QString("/%1=%2").arg(QChar(name)).arg(value, 0, 16); }

	void send(const QByteArray& data)
	{
		m_console->write(data);
		m_console->flush();
		QTest::qWait(10);  // so that it arrives separately
	}

	void waitForConnection()
	{
		QTRY_VERIFY_WITH_TIMEOUT(m_server.hasPendingConnections(), 15000);
		m_console = m_server.nextPendingConnection();
		m_console->setSocketOption(QAbstractSocket::LowDelayOption, 1);
		QTRY_VERIFY(m_app->c.isConnected());
	}

	void start(bool slip)
	{
		m_app->c.initBeforeQmlIsLoaded();
		m_app->c.setOscInputEnabled(false);
		connect(&m_app->c, &MainController::messageReceived, this, [this](OSCMessage message) {
			quint32 value = message.arguments().isEmpty() ? 0 : quint32(message.arguments()[0].toInt());
			m_received << QString("%1=%2").arg(message.pathString()).arg(value, 0, 16);
		});
		m_app->c.setOscTcpPort(m_server.serverPort());
		m_app->c.setUseOsc_1_1(slip);
		m_app->c.setUseTcp(true);
		waitForConnection();
	}

	void compare(const QStringList& expected)
	{
		QTRY_COMPARE(m_received, expected);
		m_received.clear();
	}

private slots:
	void init()
	{
		m_received.clear();
		QVERIFY(m_server.listen(QHostAddress::LocalHost, 0));
		m_app.reset(new TestApp);
	}

	void cleanup()
	{
		m_app.reset();
		m_server.close();
	}

	void udpOutput()
	{
		QUdpSocket console;
		QVERIFY(console.bind(QHostAddress(QHostAddress::LocalHost), 0));
		m_app->c.setOscUdpTxPort(console.localPort());
		m_app->c.sendOscMessage("/eos/sub/3=0.5", false);
		QTRY_VERIFY(console.hasPendingDatagrams());
		QByteArray data(int(console.pendingDatagramSize()), '\0');
		console.readDatagram(data.data(), data.size());
		OSCMessage message(data);
		QCOMPARE(message.pathString(), QString("/eos/sub/3"));
		QCOMPARE(message.value(), 0.5);
	}

	void udpRemoteControl()
	{
		QUdpSocket port;  // find a free port
		QVERIFY(port.bind(QHostAddress(QHostAddress::LocalHost), 0));
		quint16 number = port.localPort();
		port.close();
		m_app->c.initBeforeQmlIsLoaded();
		m_app->c.setOscInputEnabled(true);
		m_app->c.setOscUdpRxPort(number);
		QUdpSocket remote;
		remote.writeDatagram(oscPacket("/s2l/bass/mute", 1), QHostAddress::LocalHost, number);
		QTRY_VERIFY(m_app->c.m_bassController->getMute());
	}

	void tcpSplitPackets_data()
	{
		QTest::addColumn<bool>("slip");
		QTest::newRow("OSC 1.0") << false;
		QTest::newRow("OSC 1.1") << true;
	}

	void tcpSplitPackets()
	{
		QFETCH(bool, slip);
		start(slip);
		const quint32 value = 0xc0dbdcdd;  // all bytes that are special in SLIP
		QByteArray data = frame(slip, packet('a', value));
		for (int cut = 1; cut < data.size(); ++cut) {
			send(data.left(cut));
			send(data.mid(cut));
			send(frame(slip, packet('b', 1)));
			compare({text('a', value), text('b', 1)});
			if (QTest::currentTestFailed()) return;
		}
		// byte by byte:
		QByteArray two = data + frame(slip, packet('b', 2));
		for (char ch : two) send(QByteArray(1, ch));
		compare({text('a', value), text('b', 2)});
		// two and a half packets at once:
		send(two + data.left(9));
		send(data.mid(9));
		compare({text('a', value), text('b', 2), text('a', value)});
	}

	void slipValues()
	{
		start(true);
		for (quint32 value : {0x1u, 0xc0u, 0xdbu, 0xdcu, 0xddu, 0xb7u, 0xb8u, 0xdbdcu, 0xdbddu, 0xdbdcb7u,
				0xdbddb8u, 0xdbdbdcdcu, 0xc0c0c0c0u, 0xdbdbdbdbu}) {
			send(frame(true, packet('v', value)));
			compare({text('v', value)});
			if (QTest::currentTestFailed()) return;
		}
		// additional END bytes are allowed:
		send('\xc0' + frame(true, packet('x', 1)));
		send(frame(true, packet('y', 2)));
		compare({text('x', 1), text('y', 2)});
	}

	// the rest of an incomplete packet must not be mixed with the data of the next connection
	void reconnect()
	{
		start(false);
		send(frame(false, packet('a', 1)).left(10));
		m_app->c.setOscTcpPort(1);
		QTest::qWait(100);
		m_app->c.setOscTcpPort(m_server.serverPort());
		waitForConnection();
		send(frame(false, packet('b', 2)));
		compare({text('b', 2)});

		// now the console closes the connection, the app has to connect again on its own:
		send(frame(false, packet('c', 3)).left(10));
		m_console->disconnectFromHost();
		QTRY_VERIFY(!m_app->c.isConnected());
		waitForConnection();
		send(frame(false, packet('d', 4)));
		compare({text('d', 4)});
	}
};

SOUND2LIGHT_TEST_MAIN(TestOsc)
#include "tst_osc.moc"

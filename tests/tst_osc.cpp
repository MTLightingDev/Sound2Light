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
#include "OSCParser.h"

#include <QTcpServer>

// Answers pings like an Eos console on this computer
struct FakeConsole
{
	QTcpServer tcp;
	QUdpSocket udp;
	quint16 udpTxPort = 0;
	bool osc_1_1 = false;

	QByteArray framed(const QByteArray& packet) const
	{
		size_t size = size_t(packet.size());
		char* data = OSCStream::CreateFrame(osc_1_1 ? OSCStream::FRAME_MODE_1_1 : OSCStream::FRAME_MODE_1_0, packet.constData(), size);
		QByteArray result(data, int(size));
		delete[] data;
		return result;
	}

	FakeConsole()
	{
		QObject::connect(&tcp, &QTcpServer::newConnection, [this] {
			QTcpSocket* socket = tcp.nextPendingConnection();
			socket->write(framed(oscPacket("/eos/out/user", 1)));
			QObject::connect(socket, &QTcpSocket::readyRead, [this, socket] {
				if (socket->readAll().contains("/eos/ping")) socket->write(framed(oscPacket("/eos/out/ping")));
			});
		});
		QObject::connect(&udp, &QUdpSocket::readyRead, [this] {
			while (udp.hasPendingDatagrams()) {
				QByteArray data(int(udp.pendingDatagramSize()), '\0');
				udp.readDatagram(data.data(), data.size());
				if (!data.startsWith(QByteArray("/eos/ping\0\0\0", 12))) continue;
				QByteArray reply = QByteArray("/eos/out/ping\0\0\0", 16) + data.mid(12);  // with the same argument
				udp.writeDatagram(reply, QHostAddress::LocalHost, udpTxPort);
			}
		});
	}

	static quint16 freePort()
	{
		QUdpSocket socket;
		socket.bind(0);
		return socket.localPort();
	}
};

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

	// Windows reports for each message that the port is closed, this must not look like a received packet
	void closedUdpPort()
	{
		TestApp app;
		for (int i = 0; i < 3; ++i) { app.c.sendOscTestMessage("/t/x"); QTest::qWait(50); }
		QVERIFY2(app.c.getOscLog().filter("[In]").isEmpty(), qPrintable(app.c.getOscLog().join("\n")));
		QCOMPARE(app.sent(), QStringList({"/t/x", "/t/x", "/t/x"}));
	}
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

	void connectionCheck_data()
	{
		QTest::addColumn<bool>("tcp");
		QTest::addColumn<bool>("osc_1_1");
		QTest::addColumn<bool>("udp");
		QTest::addColumn<bool>("ownPort");
		QTest::newRow("TCP 1.0") << true << false << false << false;
		QTest::newRow("TCP 1.1 before UDP") << true << true << true << false;
		QTest::newRow("UDP with swapped ports") << false << false << true << false;
		QTest::newRow("UDP on the port in use") << false << false << true << true;
		QTest::newRow("nothing") << false << false << false << false;
	}

	void connectionCheck()
	{
		QFETCH(bool, tcp);
		QFETCH(bool, osc_1_1);
		QFETCH(bool, udp);
		QFETCH(bool, ownPort);
		TestApp app;
		app.c.initBeforeQmlIsLoaded();
		FakeConsole console;
		console.osc_1_1 = osc_1_1;
		const quint16 consoleTx = FakeConsole::freePort();
		console.udpTxPort = consoleTx;
		QVERIFY(console.tcp.listen(QHostAddress::LocalHost));
		const quint16 tcpPort = console.tcp.serverPort();
		if (!tcp) console.tcp.close();
		QVERIFY(console.udp.bind(QHostAddress(QHostAddress::LocalHost), quint16(0)));
		const quint16 consoleRx = console.udp.localPort();
		if (!udp) console.udp.close();

		// the tool expects the ports the other way round:
		app.c.setUseTcp(false);
		app.c.setOscTcpPort(FakeConsole::freePort());
		app.c.setOscUdpTxPort(consoleTx);
		app.c.setOscUdpRxPort(ownPort ? consoleTx : 0);
		ConnectionCheck& check = TestAccess::connectionCheck(app.c);
		check.setPorts({tcpPort}, {consoleTx, consoleRx}, {consoleRx, consoleTx});
		QSignalSpy finished(&check, SIGNAL(finished()));
		app.c.useConsole("127.0.0.1");
		QVERIFY(finished.wait(8000));

		QCOMPARE(check.getConnections().size(), int(tcp) + int(udp));
		QCOMPARE(app.c.getUseTcp(), tcp);
		if (tcp) {
			QCOMPARE(app.c.getOscTcpPort(), tcpPort);
			QCOMPARE(app.c.getUseOsc_1_1(), osc_1_1);
			QTRY_VERIFY(app.c.isConnected());
		} else if (udp) {
			QCOMPARE(app.c.getOscUdpTxPort(), consoleRx);
			QCOMPARE(app.c.getOscUdpRxPort(), consoleTx);
		} else {
			QCOMPARE(app.c.getOscUdpTxPort(), consoleTx);  // not changed
		}
	}
};

SOUND2LIGHT_TEST_MAIN(TestOsc)
#include "tst_osc.moc"

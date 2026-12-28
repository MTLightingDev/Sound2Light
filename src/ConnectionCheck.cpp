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

#include "ConnectionCheck.h"
#include "OSCParser.h"

// times in ms:
static const int CONNECT_TIMEOUT = 1500;  // for a TCP connection
static const int GREETING_TIMEOUT = 500;  // Eos sends its state after connecting, which shows the framing it uses
static const int TCP_TIMEOUT = 4000;  // a busy console needs time to answer
static const int UDP_TIMEOUT = 1500;
static const int UDP_REPEAT = 500;  // UDP messages can get lost

static const QByteArray REPLY = "/eos/out/ping";
static const char SLIP_FRAME = '\xc0';
static const int MAX_RECEIVED = 1 << 20;  // bytes
// Eos sends the argument of a ping back. It contains the port, which shows on which one the ping arrived.
static const QString PING_ARGUMENT = "s2l-check-";

static QByteArray createPing(const QString& argument)
{
	OSCPacketWriter writer("/eos/ping");
	writer.AddString(argument.toStdString());
	size_t size;
	char* data = writer.Create(size);
	const QByteArray packet(data, int(size));
	delete[] data;
	return packet;
}

// returns the list with the first value moved or added to the front
static QList<quint16> withFirst(quint16 first, QList<quint16> list)
{
	list.removeAll(first);
	if (first) list.prepend(first);
	return list;
}

ConnectionCheck::ConnectionCheck(QObject* parent)
	: QObject(parent)
	, m_step(Idle)
	// 3032 is the usual port, 3037 and 3038 are for other apps and always use OSC 1.1
	, m_defaultTcpPorts({3032, 3037, 3038})
	// typical are 8000 and 8001, but which one is used for which direction is up to the user of the console
	, m_defaultUdpTxPorts({8001, 8000})
	// 8002 is used if Eos runs on the same computer and occupies one of the others
	, m_defaultUdpRxPorts({8000, 8001, 8002})
	, m_currentUdpRxPort(0)
	, m_udpSender(nullptr)
	, m_udpRounds(0)
{
	m_timer.setInterval(50);
	connect(&m_timer, &QTimer::timeout, this, &ConnectionCheck::update);
}

void ConnectionCheck::setPorts(const QList<quint16>& tcp, const QList<quint16>& udpTx, const QList<quint16>& udpRx)
{
	m_defaultTcpPorts = tcp;
	m_defaultUdpTxPorts = udpTx;
	m_defaultUdpRxPorts = udpRx;
}

void ConnectionCheck::start(const QHostAddress& address, quint16 tcpPort, quint16 udpTxPort, quint16 udpRxPort)
{
	stopSockets();
	m_address = address;
	m_connections.clear();
	m_tcpPorts = withFirst(tcpPort, m_defaultTcpPorts);
	m_udpTxPorts = withFirst(udpTxPort, m_defaultUdpTxPorts);
	m_udpRxPorts = withFirst(udpRxPort, m_defaultUdpRxPorts);
	m_currentUdpRxPort = udpRxPort;
	startTcp();
	m_timer.start();
	emit changed();
}

void ConnectionCheck::startTcp()
{
	m_step = Tcp;
	m_time.start();
	for (quint16 port : m_tcpPorts) {
		for (bool osc_1_1 : {false, true}) {
			auto* socket = new QTcpSocket(this);
			const int index = m_attempts.size();
			m_attempts << Attempt{socket, port, osc_1_1, QByteArray(), false, false, false};
			connect(socket, &QTcpSocket::readyRead, this, [this, index] { onTcpData(index); });
			socket->connectToHost(m_address, port);
		}
	}
}

void ConnectionCheck::sendTcpPing(Attempt& attempt)
{
	const QByteArray packet = createPing(PING_ARGUMENT + QString::number(attempt.port));
	size_t size = size_t(packet.size());
	char* frame = OSCStream::CreateFrame(attempt.osc_1_1 ? OSCStream::FRAME_MODE_1_1 : OSCStream::FRAME_MODE_1_0, packet.constData(), size);
	attempt.socket->write(frame, qint64(size));
	delete[] frame;
	attempt.pingSent = true;
}

void ConnectionCheck::onTcpData(int index)
{
	if (m_step != Tcp || index >= m_attempts.size()) return;
	Attempt& attempt = m_attempts[index];
	if (attempt.done) return;
	attempt.received += attempt.socket->readAll();
	if (attempt.received.isEmpty()) return;

	const bool consoleUses_1_1 = attempt.received.at(0) == SLIP_FRAME;
	if (consoleUses_1_1 != attempt.osc_1_1) {
		attempt.done = true;  // the other attempt on this port is the right one
		return;
	}
	if (!attempt.pingSent) sendTcpPing(attempt);
	if (attempt.received.contains(REPLY)) {
		attempt.works = attempt.done = true;
	} else if (attempt.received.size() > MAX_RECEIVED) {
		attempt.done = true;  // this is something else
	}
}

void ConnectionCheck::update()
{
	const qint64 elapsed = m_time.elapsed();
	if (m_step == Tcp) {
		bool waiting = false;
		for (Attempt& attempt : m_attempts) {
			if (attempt.done) continue;
			const auto state = attempt.socket->state();
			if (state == QAbstractSocket::UnconnectedState
					|| (state != QAbstractSocket::ConnectedState && elapsed > CONNECT_TIMEOUT)) {
				attempt.done = true;
				continue;
			}
			if (state == QAbstractSocket::ConnectedState && !attempt.pingSent && elapsed > GREETING_TIMEOUT) sendTcpPing(attempt);
			waiting = true;
		}
		if (!waiting || elapsed > TCP_TIMEOUT) finishTcp();
	} else if (m_step == Udp) {
		// the console has only one pair of ports, so the first reply is enough:
		const bool answered = !m_connections.isEmpty() && !m_connections.last().toMap().value("useTcp").toBool();
		if (elapsed > m_udpRounds * UDP_REPEAT && !answered) sendUdpPings();
		if (answered || elapsed > UDP_TIMEOUT) {
			stopSockets();
			emit changed();
			emit finished();
		}
	}
}

void ConnectionCheck::finishTcp()
{
	for (const Attempt& attempt : m_attempts) {
		if (!attempt.works) continue;
		const QString protocol = attempt.osc_1_1 ? "TCP 1.1" : "TCP 1.0";
		m_connections << QVariantMap{
			{"useTcp", true},
			{"osc_1_1", attempt.osc_1_1},
			{"tcpPort", attempt.port},
			{"text", QString("%1, port %2").arg(protocol).arg(attempt.port)}
		};
	}
	stopSockets();
	startUdp();
	emit changed();
}

void ConnectionCheck::startUdp()
{
	m_step = Udp;
	m_udpRounds = 0;
	for (quint16 port : m_udpRxPorts) {
		auto* socket = new QUdpSocket(this);
		if (!socket->bind(port)) {
			// used by another program, or by the tool itself, see handleMessage()
			delete socket;
			continue;
		}
		connect(socket, &QUdpSocket::readyRead, this, [this, socket, port] {
			while (socket->hasPendingDatagrams()) {
				QByteArray data(int(socket->pendingDatagramSize()), '\0');
				socket->readDatagram(data.data(), data.size());
				if (!data.startsWith(REPLY)) continue;
				const OSCMessage message(data);
				if (message.isValid() && !message.arguments().isEmpty()) addUdpReply(message.arguments().first().toString(), port);
			}
		});
		m_udpSockets << socket;
	}
	m_udpSender = new QUdpSocket(this);
	m_timer.start();
	m_time.start();
	sendUdpPings();
}

void ConnectionCheck::sendUdpPings()
{
	++m_udpRounds;
	for (quint16 port : m_udpTxPorts) {
		m_udpSender->writeDatagram(createPing(PING_ARGUMENT + QString::number(port)), m_address, port);
	}
}

void ConnectionCheck::handleMessage(const OSCMessage& message)
{
	if (m_step != Udp || message.pathString() != REPLY || message.arguments().isEmpty()) return;
	addUdpReply(message.arguments().first().toString(), m_currentUdpRxPort);
}

void ConnectionCheck::addUdpReply(const QString& argument, quint16 rxPort)
{
	if (!argument.startsWith(PING_ARGUMENT)) return;
	const quint16 txPort = argument.mid(PING_ARGUMENT.size()).toUShort();
	if (!m_udpTxPorts.contains(txPort)) return;
	const QVariantMap connection{
		{"useTcp", false},
		{"udpTxPort", txPort},
		{"udpRxPort", rxPort},
		{"text", QString("UDP, Tx %1, Rx %2").arg(txPort).arg(rxPort)}
	};
	if (m_connections.contains(connection)) return;  // Eos may answer more than once
	m_connections << connection;
	emit changed();
}

void ConnectionCheck::stopSockets()
{
	m_timer.stop();
	m_step = Idle;
	// not deleted at once, because this may be called by one of their signals:
	auto discard = [this](QAbstractSocket* socket) {
		socket->disconnect(this);
		socket->abort();
		socket->deleteLater();
	};
	for (const Attempt& attempt : m_attempts) discard(attempt.socket);
	for (QUdpSocket* socket : m_udpSockets) discard(socket);
	if (m_udpSender) discard(m_udpSender);
	m_attempts.clear();
	m_udpSockets.clear();
	m_udpSender = nullptr;
}

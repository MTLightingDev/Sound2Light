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

#ifndef CONNECTIONCHECK_H
#define CONNECTIONCHECK_H

#include "OSCMessage.h"

#include <QElapsedTimer>
#include <QHostAddress>
#include <QObject>
#include <QTcpSocket>
#include <QTimer>
#include <QUdpSocket>
#include <QVariantList>

// Finds out which protocols and ports an Eos console answers on. TCP is tried first.
// It only sends "/eos/ping", which doesn't change anything at the console.
class ConnectionCheck : public QObject
{
	Q_OBJECT

	Q_PROPERTY(bool running READ isRunning NOTIFY changed)
	// address of the console that is or was checked, empty before the first check
	Q_PROPERTY(QString address READ getAddress NOTIFY changed)
	// the connections that work, best first: maps with useTcp, osc_1_1, tcpPort, udpTxPort, udpRxPort and text
	Q_PROPERTY(QVariantList connections READ getConnections NOTIFY changed)

public:
	explicit ConnectionCheck(QObject* parent = nullptr);

	bool isRunning() const { return m_step != Idle; }
	QString getAddress() const { return m_address.toString(); }
	QVariantList getConnections() const { return m_connections; }

	// sets the ports that are always tried, in this order, only changed by tests
	void setPorts(const QList<quint16>& tcp, const QList<quint16>& udpTx, const QList<quint16>& udpRx);

	// starts a check, a running one is cancelled
	// - the ports are the ones currently in use, they are tried before the others
	void start(const QHostAddress& address, quint16 tcpPort, quint16 udpTxPort, quint16 udpRxPort);

public slots:
	// to be called with messages that the tool itself receives, because its UDP port can't be opened a second time
	void handleMessage(const OSCMessage& message);

signals:
	void changed();
	void finished();

private:
	enum Step { Idle, Tcp, Udp };

	// a TCP connection with one kind of framing
	struct Attempt
	{
		QTcpSocket*	socket;
		quint16		port;
		bool		osc_1_1;
		QByteArray	received;
		bool		pingSent;
		bool		done;
		bool		works;
	};

	void startTcp();
	void startUdp();
	void sendUdpPings();
	void onTcpData(int index);
	void sendTcpPing(Attempt& attempt);
	// ends the current step if there is nothing left to wait for, or if its time is over
	void update();
	void finishTcp();
	void addUdpReply(const QString& argument, quint16 rxPort);
	void stopSockets();

	QHostAddress		m_address;  // address of the console
	Step				m_step;  // what is being tried at the moment
	QList<quint16>		m_defaultTcpPorts, m_defaultUdpTxPorts, m_defaultUdpRxPorts;  // ports that are always tried
	QList<quint16>		m_tcpPorts, m_udpTxPorts, m_udpRxPorts;  // ports to try in this check
	quint16				m_currentUdpRxPort;  // the port the tool itself receives on when it uses UDP
	QList<Attempt>		m_attempts;  // all TCP connections of this check
	QList<QUdpSocket*>	m_udpSockets;  // one for each port to listen on
	QUdpSocket*			m_udpSender;  // sends the UDP pings
	QElapsedTimer		m_time;  // time since the start of the step
	int					m_udpRounds;  // how often the UDP pings were sent
	QTimer				m_timer;  // Timer that calls update()
	QVariantList		m_connections;  // result
};

#endif // CONNECTIONCHECK_H

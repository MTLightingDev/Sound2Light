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

// On and off messages of a trigger, muting, and the remote control of mute and BPM
#include "TestApp.h"

#include <QTcpServer>
#include <QTcpSocket>

class TestTriggers : public QObject
{
	Q_OBJECT

	std::unique_ptr<TestApp> m_app;
	MainController& c() { return m_app->c; }
	TriggerGenerator& bass() { return TestAccess::bass(c()); }

	void setMessages(const QString& on, const QString& off)
	{
		bass().getOscParameters().setOnMessage(on);
		bass().getOscParameters().setOffMessage(off);
	}
	void on() { bass().getTriggerFilter().triggerOn(); QTest::qWait(20); }
	void off() { bass().getTriggerFilter().triggerOff(); QTest::qWait(20); }
	void osc(const QString& path, int argument = -1)
	{
		TestAccess::mapping(c()).handleMessage(OSCMessage(oscPacket(path, argument)));
	}
	bool bpmState(bool automatic, bool active)
	{
		return c().getAutoBpm() == automatic && c().getBPMActive() == active
				&& TestAccess::bpmTimerIsActive(c()) == active;
	}

private slots:
	void init()
	{
		m_app.reset(new TestApp);
		setMessages("/t/on", "/t/off");
	}
	void cleanup() { m_app.reset(); }

	void onAndOff()
	{
		on(); off();
		QCOMPARE(m_app->sent(), QStringList({"/t/on", "/t/off"}));
		setMessages("", "/t/off");
		on(); off();
		QCOMPARE(m_app->sent(), QStringList({"/t/off"}));
	}

	// a light must not stay on because its band was muted
	void muteWhileOn()
	{
		on();
		bass().setMute(true);
		QCOMPARE(m_app->sent(), QStringList({"/t/on", "/t/off"}));
		off(); on(); off();
		QCOMPARE(m_app->sent(), QStringList());
		bass().toggleMute();
		on();
		bass().toggleMute();
		off();
		QCOMPARE(m_app->sent(), QStringList({"/t/on", "/t/off"}));
	}

	// undo releases what is on, and must not send the off message (maybe a cue) of a target that was never switched on
	void undoTargetWhileOn()
	{
		auto* controller = c().m_bassController;
		controller->setOscMessages("/t/old_on", "/t/old_off", "", 0, 1, "old");
		QTest::qWait(800);  // the next change is another step
		controller->setOscMessages("/t/new_on", "/t/new_off", "", 0, 1, "new");
		on();
		c().undo();
		QCOMPARE(m_app->sent(), QStringList({"/t/new_on", "/t/new_off"}));
		off();
		QCOMPARE(m_app->sent(), QStringList());
		on(); off();
		QCOMPARE(m_app->sent(), QStringList({"/t/old_on", "/t/old_off"}));
	}

	// the message window can be used while the music is playing
	void changeTargetWhileOn()
	{
		auto* controller = c().m_bassController;
		on();
		controller->setOscMessages("/t/new_on", "/t/new_off", "", 0, 1, "new");
		QCOMPARE(m_app->sent(), QStringList({"/t/on", "/t/off"}));
		off();
		QCOMPARE(m_app->sent(), QStringList());
		on();
		controller->setOscMessages("/t/new_on", "/t/new_off", "", 0, 1, "other name");  // the same target stays on
		QCOMPARE(m_app->sent(), QStringList({"/t/new_on"}));
		off();
		QCOMPARE(m_app->sent(), QStringList({"/t/new_off"}));
	}

	// undo can mute or switch off again, which releases what is on
	void undoWhileOn()
	{
		bass().setMute(true);
		c().m_loMidController->setThreshold(0.6);  // makes the mute state known to undo
		c().m_bassController->setMute(false);
		on();
		c().undo();
		QVERIFY(bass().getMute());
		QCOMPARE(m_app->sent(), QStringList({"/t/on", "/t/off"}));

		off();
		c().m_bassController->setMute(false);
		c().setOscEnabled(false);
		c().setOscEnabled(true);
		on();
		c().undo();
		QVERIFY(!c().getOscEnabled());
		QCOMPARE(m_app->sent(), QStringList({"/t/on", "/t/off"}));
	}

	void disableOutputWhileOn()
	{
		on();
		c().setOscEnabled(false);
		QCOMPARE(m_app->sent(), QStringList({"/t/on", "/t/off"}));
		off(); on(); off();
		QCOMPARE(m_app->sent(), QStringList());
		c().setOscEnabled(true);
		on(); off();
		QCOMPARE(m_app->sent(), QStringList({"/t/on", "/t/off"}));
	}

	void quitWhileOn_data()
	{
		QTest::addColumn<bool>("tcp");
		QTest::newRow("UDP") << false;
		QTest::newRow("TCP") << true;
	}

	void quitWhileOn()
	{
		QFETCH(bool, tcp);
		QTcpServer server;
		QTcpSocket* console = nullptr;
		if (tcp) {
			QVERIFY(server.listen(QHostAddress::LocalHost));
			c().setOscTcpPort(server.serverPort());
			c().setUseTcp(true);
			QTRY_VERIFY(server.hasPendingConnections());
			console = server.nextPendingConnection();
			QTRY_VERIFY(c().isConnected());
		}
		on();
		c().onExit();
		QCOMPARE(m_app->sent(), QStringList({"/t/on", "/t/off"}));
		if (!tcp) return;
		// the tool is closed now, so its event loop doesn't send anything anymore:
		QByteArray received;
		while (!received.contains("/t/off") && console->waitForReadyRead(1000)) received += console->readAll();
		QVERIFY(received.contains("/t/off"));
	}

	void loadPresetWhileOn()
	{
		QVERIFY(c().savePresetAs(m_app->path("open.s2l")));
		bass().setMute(true);
		setMessages("/t/other", "/t/otherOff");
		QVERIFY(c().savePresetAs(m_app->path("muted.s2l")));
		c().loadPreset(m_app->path("open.s2l"));
		QVERIFY(!bass().getMute());
		m_app->sent();
		on();
		c().loadPreset(m_app->path("muted.s2l"));
		QVERIFY(bass().getMute());
		off(); on(); off();
		QCOMPARE(m_app->sent(), QStringList({"/t/on", "/t/off"}));
	}

	void remoteMute_data()
	{
		QTest::addColumn<QString>("name");
		for (const char* name : {"bpm", "bass", "lo_mid", "hi_mid", "high", "level", "silence"}) QTest::newRow(name) << name;
	}

	void remoteMute()
	{
		QFETCH(QString, name);
		QMap<QString, TriggerGuiController*> bands{{"bass", c().m_bassController}, {"lo_mid", c().m_loMidController},
			{"hi_mid", c().m_hiMidController}, {"high", c().m_highController},
			{"level", c().m_envelopeController}, {"silence", c().m_silenceController}};
		auto muted = [&] { return name == "bpm" ? c().getBPMMute() : bands[name]->getMute(); };
		QString path = "/s2l/" + name + "/mute";
		osc(path, 1);
		QVERIFY(muted());
		osc(path, 0);  // releasing the button does nothing
		QVERIFY(muted());
		osc(path, 1);
		QVERIFY(!muted());
		osc(path);  // without argument
		QVERIFY(muted());
	}

	void remoteBpm_data()
	{
		QTest::addColumn<bool>("waveform");
		QTest::newRow("waveform off") << false;
		QTest::newRow("waveform on") << true;
	}

	void remoteBpm()
	{
		QFETCH(bool, waveform);
		const QString feedback = "/s2l/out/bpm/enabled=";
		c().setWaveformVisible(waveform);
		m_app->sent();
		osc("/s2l/bpm/enabled", 1);
		QVERIFY(bpmState(true, true));
		QCOMPARE(m_app->sent(feedback), QStringList(feedback + "1"));
		osc("/s2l/bpm/enabled", 0);
		QVERIFY(bpmState(false, waveform));
		QCOMPARE(m_app->sent(feedback), QStringList(feedback + "0"));
		osc("/s2l/bpm/enabled/toggle", 1);
		osc("/s2l/bpm/enabled/toggle", 0);
		QVERIFY(bpmState(true, true));
		c().triggerBeat();  // tapping turns the detection off
		QVERIFY(bpmState(false, waveform));
	}

	// ------------------------------ Message log ------------------------------

	MessageLog& log() { return *qobject_cast<MessageLog*>(m_app->engine->rootContext()->contextProperty("messageLog").value<QObject*>()); }

	QStringList shown(int role = MessageLog::TextRole)
	{
		QStringList result;
		for (int i = 0; i < log().getCount(); ++i) result << log().data(log().index(i), role).toString();
		return result;
	}

	void messageSources()
	{
		log().clear();
		log().setActive(true);
		on(); off();
		c().sendOscTestMessage("/t/test");
		osc("/s2l/bass/mute", 1);
		osc("/s2l/bass/mute", 1);
		log().refresh();
		QCOMPARE(shown(MessageLog::SourceRole).mid(shown().indexOf("/t/test")), QStringList({"Test", "Bass", "Bass"}));
		log().setSource("Bass");
		QCOMPARE(shown(), QStringList({"/t/off", "/t/on"}));
		log().setSource("Feedback");
		QCOMPARE(shown(), QStringList({"/s2l/out/bass/mute=0", "/s2l/out/bass/mute=1"}));
		// a source is only valid for the messages of one trigger:
		log().addOutgoing("/t/other");
		log().setSource("");
		QCOMPARE(shown(MessageLog::SourceRole).first(), QString());
	}

	void foldedMessages()
	{
		auto level = [&](const QString& source, const QString& message) {
			const MessageLog::Origin origin(log(), source, true);
			log().addOutgoing(message);
		};
		log().clear();
		log().setActive(true);
		log().addIncoming("/s2l/first");
		// two triggers at the same time, more messages than the log can hold:
		for (int i = 0; i < 2 * MessageLog::MAX_ENTRIES; ++i) {
			level("Bass", QString("/t/a=%1").arg(i));
			level("High", QString("/t/b=%1").arg(i));
		}
		log().refresh();
		QCOMPARE(shown(), QStringList({"/t/b=1999", "/t/a=1999", "/s2l/first"}));
		QCOMPARE(shown(MessageLog::RepeatsRole), QStringList({"2000", "2000", "1"}));
		QVERIFY(log().getText().endsWith("/t/b=1999 (High) (2000 messages)"));
		level("Bass", "/t/a=0");
		log().refresh();
		QCOMPARE(shown().at(1), QString("/t/a=0"));
		QCOMPARE(shown(MessageLog::RepeatsRole).at(1), QString("2001"));

		// after a pause, there is a new entry:
		QTest::qWait(2100);
		level("Bass", "/t/a=1");
		log().refresh();
		QCOMPARE(shown(), QStringList({"/t/a=1", "/t/b=1999", "/t/a=0", "/s2l/first"}));

		log().setFolded(false);
		QCOMPARE(log().getCount(), int(MessageLog::MAX_ENTRIES));
		QCOMPARE(shown().first(), QString("/t/a=1"));
		log().setSearch("bass  T/A");
		QVERIFY(log().getCount() > 400);
		QCOMPARE(QSet<QString>::fromList(shown(MessageLog::SourceRole)), QSet<QString>({"Bass"}));

		// a pause also keeps messages that are not in the log anymore:
		log().setSearch("");
		log().setPaused(true);
		const QStringList before = shown();
		for (int i = 0; i < 2 * MessageLog::MAX_ENTRIES; ++i) level("Bass", "/t/c=1");
		log().refresh();
		QCOMPARE(shown(), before);
		QCOMPARE(log().getWaiting(), int(MessageLog::MAX_ENTRIES));
		log().setFolded(true);
		QCOMPARE(shown().first(), QString("/t/a=1"));
		log().setPaused(false);
		QCOMPARE(shown().first(), QString("/t/c=1"));
	}
};

SOUND2LIGHT_TEST_MAIN(TestTriggers)
#include "tst_triggers.moc"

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

// Tests of the effect that is kept on the beat, with a simulated console and clock.

#include "TestApp.h"

#include <QTcpServer>

#include <cmath>

// An effect as it was measured in Eos 3.3.11
struct Console
{
	double now = 0;
	double delay = 0.027;  // from a message to the output
	double storedBpm = 12;
	bool running = false;
	double position = 0;  // in cycles, at the output
	double bpm = 0;
	double stoppedAt = -1;
	QStringList log;
	QList<QPair<double, QString>> queue;

	void receive(const QString& path, const QString& argument)
	{
		log << path + (argument.isEmpty() ? "" : "=" + argument);
		queue.append({now + delay, log.last()});
	}
	void advance(double seconds)
	{
		now += seconds;
		if (running) position += seconds * bpm / 60;
		while (!queue.isEmpty() && queue.first().first <= now) apply(queue.takeFirst().second);
	}
	void apply(const QString& message)
	{
		const bool off = message.endsWith("/sub/9=0") || message.endsWith("Chan 1 Thru 4 Effect #") || message == "/off";
		const bool on = message.endsWith("/sub/9=1") || message.endsWith("Chan 1 Thru 4 Effect 916 #") || message == "/on";
		if (off) { running = false; stoppedAt = now; }
		// it doesn't start again without a pause, and an effect that runs is not restarted:
		if (on && !running && now - stoppedAt >= 0.05) { running = true; position = 0; bpm = storedBpm; }
		const QString command = "/eos/user/0/newcmd=Effect 916 BPM ";
		if (running && message.startsWith(command)) bpm = std::floor(message.mid(command.size()).remove(" #").toDouble());
	}
};

struct Setup
{
	Console console;
	double tempo = 120;
	EffectSync sync{[this](const QString& p, const QString& a) { console.receive(p, a); }, [this] { return tempo; }};
	double firstBeat = 0;  // time of the last press
	double largestStep = 0;  // of the speed, compared with the one that is needed

	explicit Setup(const QString& speed = "1/1", const QString& restart = "submaster")
	{
		console.now = 100;
		sync.setClock([this] { return console.now; }, [this](double seconds) {
			for (int i = 0; i < 20; ++i) console.advance(seconds / 20);  // in steps, it applies messages at the end of each
		});
		sync.setEffect(916);
		sync.setSpeed(speed);
		sync.setRestart(restart);
		sync.setSubmaster(9);
		sync.setChannels("1 Thru 4");
		sync.setOffMessage("/off");
		sync.setOnMessage("/on");
	}
	void press() { firstBeat = console.now; sync.markFirstBeat(); sync.start(); }
	void resync() { firstBeat = console.now; sync.markFirstBeat(); sync.restart(); }
	void run(double seconds, double step = 0.01)
	{
		for (double end = console.now + seconds; console.now < end;) { console.advance(step); sync.update(); }
	}
	// runs until the first message of a restart was sent. Returns false if there is none.
	bool runUntilOff()
	{
		const int count = console.log.size();
		for (int i = 0; i < 1000; ++i) {
			run(0.01);
			if (console.log.size() > count && console.log.last() == "/eos/user/0/sub/9=0") return true;
		}
		return false;
	}
	// returns how late the output is, in ms
	double lateness(double beatsPerCycle) const
	{
		const double cycle = beatsPerCycle * 60 / tempo;
		double difference = (console.now - firstBeat) / cycle - console.position;
		return (difference - std::round(difference)) * cycle * 1000;
	}
};

// two effects, the simulated console and clock, and music with the beat at every full 60 / tempo
struct Music
{
	Console console;
	double tempo = 0;  // that was detected
	double bpm = 126, start = 100.1;  // of the music
	bool autoBpm = true, output = true;
	QStringList log;
	SyncController sync{[this](const QString& p, const QString& a) { log << p + '=' + a; console.receive(p, a); },
		{[this] { return tempo; }, [this] { return autoBpm; }, [this] { return output; }}};
	EffectSync* effect;

	Music()
	{
		console.now = 100;
		sync.setClock([this] { return console.now; }, [this](double s) { console.advance(s); });
		effect = sync.addEffect(916, "1/4");
		effect->setSubmaster(9);
		sync.addEffect(917, "1/1")->setSubmaster(8);
	}
	void run(double seconds)
	{
		for (double end = console.now + seconds, next = console.now; console.now < end;) {
			console.advance(0.01);
			for (EffectSync* e : sync.getEffects()) e->update();
			if (console.now < next) continue;
			next += 0.25;
			BPMDetector::Beat beat;
			beat.bpm = tempo > 0 ? bpm : 0;
			beat.age = std::fmod(console.now - start, 60 / bpm);
			beat.clarity = 8;
			sync.addBeat(beat);
		}
	}
	// how late the output of the first effect is, in ms. If any is true, each beat may be the first one.
	double lateness(double firstBeat, bool any) const
	{
		const double cycle = (any ? 1 : 4) * 60 / bpm;
		double difference = (console.now - firstBeat) / cycle - console.position * (any ? 4 : 1);
		return (difference - std::round(difference)) * cycle * 1000;
	}
};

class TestSync : public QObject
{
	Q_OBJECT

private slots:

	void startsOnTheBeat_data()
	{
		QTest::addColumn<QString>("restart");
		for (const char* restart : {"submaster", "channels", "messages"}) QTest::newRow(restart) << restart;
	}
	void startsOnTheBeat()
	{
		QFETCH(QString, restart);
		Setup s("1/1", restart);
		s.console.running = true;  // it is already somewhere
		s.console.position = 0.3;
		s.press();
		QCOMPARE(s.sync.getStatus(), QString("Waiting for the beat"));
		s.run(1);
		QVERIFY(s.console.running);
		QCOMPARE(s.console.bpm, 120.0);  // and not the stored speed
		QVERIFY2(qAbs(s.lateness(1)) <= 20, qPrintable(QString::number(s.lateness(1))));
		QCOMPARE(s.sync.getStatus(), QString("Following the beat"));
	}

	void multipliers_data()
	{
		QTest::addColumn<double>("tempo");
		QTest::addColumn<QString>("speed");
		QTest::addColumn<double>("beats");
		QTest::newRow("whole notes") << 120.0 << "1/4" << 4.0;
		QTest::newRow("whole notes, 31.5 BPM") << 126.0 << "1/4" << 4.0;
		QTest::newRow("two beats") << 101.0 << "1/2" << 2.0;
		QTest::newRow("beat, decimals") << 120.9 << "1/1" << 1.0;
		QTest::newRow("double") << 97.3 << "2/1" << 0.5;
		QTest::newRow("four bars") << 128.0 << "1/16" << 16.0;
		QTest::newRow("very slow") << 75.0 << "1/32" << 32.0;
	}
	// the effect must not drift away, although Eos ignores decimals
	void multipliers()
	{
		QFETCH(double, tempo); QFETCH(QString, speed); QFETCH(double, beats);
		Setup s(speed);
		s.tempo = tempo;
		QCOMPARE(s.sync.getBeatsPerCycle(), beats);
		s.press();
		s.run(60);
		s.console.log.clear();
		double largest = 0;
		for (int i = 0; i < 300; ++i) { s.run(1); largest = qMax(largest, qAbs(s.lateness(beats))); }
		QVERIFY2(largest <= qMax(25.0, 0.08 * 60000 / tempo), qPrintable(QString::number(largest)));
		QVERIFY2(s.console.log.size() < 6 * 300, qPrintable(QString::number(s.console.log.size())));  // not too many messages, very slow speeds need the most
		QVERIFY(s.console.log.filter("sub").isEmpty());  // and never restarted
	}
	void speeds_data()
	{
		QTest::addColumn<double>("bpm");  // at a tempo of 120
		QTest::newRow("1/4") << 30.0; QTest::newRow("1/8") << 15.0; QTest::newRow("1/16") << 7.5;
		QTest::newRow("1/18") << 120 / 18.0; QTest::newRow("1/36") << 120 / 36.0; QTest::newRow("1/1") << 120.0;
		QTest::newRow("1/3") << 40.0; QTest::newRow("1/6") << 20.0; QTest::newRow("2/3") << 80.0; QTest::newRow("3/4") << 90.0;
		QTest::newRow("3/1") << 360.0;
	}
	// a chase with one light for each beat: each light has to be on its beat, during the whole cycle
	void speeds()
	{
		QFETCH(double, bpm);
		Setup s(QTest::currentDataTag());
		QVERIFY2(qAbs(s.sync.getEffectBpm() - bpm) < 1e-6, qPrintable(QString::number(s.sync.getEffectBpm())));
		s.press();
		s.run(6);
		QVERIFY(s.console.running);
		double largest = 0;
		for (int i = 0; i < 1200; ++i) { s.run(0.1); largest = qMax(largest, qAbs(s.lateness(120 / bpm))); }
		QVERIFY2(largest <= 45, qPrintable(QString::number(largest)));  // less than a tenth of a beat
		QCOMPARE(s.console.log.filter("sub").size(), 2);
		QVERIFY2(s.console.log.size() < 6 * 126, qPrintable(QString::number(s.console.log.size())));
	}
	// a press that is one of eight beats off must not take a long time
	void longCycleRestarts()
	{
		Setup s("1/8");
		s.press();
		s.run(4.6);
		s.press();
		s.run(1.5);
		QCOMPARE(s.console.log.filter("sub").size(), 4);
		QVERIFY2(qAbs(s.lateness(8)) <= 45, qPrintable(QString::number(s.lateness(8))));
	}
	// Resync has to begin the cycle again, also if the effect seems to be on the beat already: only the lights show where
	// it really is, and somebody else may have started it again at the console
	void resyncRestarts_data()
	{
		QTest::addColumn<QString>("speed");
		QTest::addColumn<double>("beats");
		QTest::addColumn<double>("away");  // in cycles
		for (const char* speed : {"1/1", "1/2", "1/4", "1/8", "1/16"}) {
			for (double away : {0.0, 0.25, 0.5}) {
				QTest::addRow("%s, %g away", speed, away) << speed << QString(speed).mid(2).toDouble() << away;
			}
		}
	}
	void resyncRestarts()
	{
		QFETCH(QString, speed); QFETCH(double, beats); QFETCH(double, away);
		Setup s(speed);
		s.press();
		s.run(s.firstBeat + 32 * 0.5 - s.console.now);  // the first beat of a cycle, in all of them
		s.console.position += away;
		s.console.log.clear();
		s.resync();
		s.run(0.6);  // at the latest on the next beat
		QCOMPARE(s.console.log.filter("sub"), QStringList({"/eos/user/0/sub/9=0", "/eos/user/0/sub/9=1"}));
		QVERIFY(s.console.running);
		QVERIFY2(s.console.position < 1.7 / beats, qPrintable(QString::number(s.console.position)));  // the first light
		s.run(4);
		QVERIFY2(qAbs(s.lateness(beats)) <= 45, qPrintable(QString::number(s.lateness(beats))));
		QCOMPARE(s.console.log.filter("sub").size(), 2);  // only once
	}
	void speedList()
	{
		const QStringList speeds = EffectSync::getSpeeds();
		QCOMPARE(speeds.toSet().size(), speeds.size());
		QCOMPARE(speeds.first(), Setup("nothing").sync.getSpeed());  // the default
		Setup s;
		for (const QString& speed : speeds) { s.sync.setSpeed(speed); QCOMPARE(s.sync.getSpeed(), speed); QVERIFY(s.sync.getBeatsPerCycle() > 0.2); }
	}

	void quarterSpeed()
	{
		Setup s("1/4");
		s.press();
		s.run(3);
		QCOMPARE(s.console.bpm, 30.0);
		QVERIFY(s.console.log.last().endsWith("Effect 916 BPM 030 #"));
	}

	// a small difference is corrected without a restart, if nobody has pressed Resync
	void nudge()
	{
		Setup s;
		s.press();
		s.run(5);
		s.console.log.clear();
		s.run(0.08);  // 80 ms after a beat, or so
		s.run(std::ceil((s.console.now - s.firstBeat) / 0.5) * 0.5 + 0.06 - (s.console.now - s.firstBeat));
		s.press();
		s.run(2);
		QVERIFY(s.console.log.filter("sub").isEmpty());
		QVERIFY2(qAbs(s.lateness(1)) <= 20, qPrintable(QString::number(s.lateness(1))));
	}
	// an effect in a cue can't begin again, Resync must not stop it
	void resyncInCue()
	{
		Setup s("1/4", "none");
		s.console.running = true;
		s.resync();
		s.run(2);
		s.resync();
		s.run(2);
		QVERIFY(s.console.running);
		QVERIFY(s.console.log.filter("sub").isEmpty());
		QVERIFY(s.sync.isActive());
	}
	// with the beat of the music, all effects begin again on the beat that is closest to the press
	void resyncWithMusic_data()
	{
		QTest::addColumn<double>("pressed");  // in s, after the beat
		QTest::newRow("early") << -0.1;
		QTest::newRow("exact") << 0.0;
		QTest::newRow("late") << 0.1;
	}
	void resyncWithMusic()
	{
		QFETCH(double, pressed);
		Music m;
		m.tempo = m.bpm;
		m.run(8);
		const double beat = 60 / m.bpm;
		for (int i = 0; i < 4; ++i) {  // on each beat of a bar
			const double first = m.start + (std::ceil((m.console.now + 1 - m.start) / beat / 4) * 4 + i) * beat;
			m.run(first + pressed - m.console.now);
			m.log.clear();
			m.sync.markFirstBeat();
			m.sync.restart();
			m.run(beat);
			for (const char* sub : {"8", "9"}) {
				const QString path = QString("/eos/user/0/sub/") + sub;
				QCOMPARE(m.log.filter(path), QStringList({path + "=0", path + "=1"}));
			}
			QVERIFY2(m.console.position < 0.3, qPrintable(QString::number(m.console.position)));  // the first light
			m.run(5);
			QVERIFY2(qAbs(m.lateness(first, false)) < 45, qPrintable(QString::number(m.lateness(first, false))));
		}
	}
	// a large one restarts it
	void restartsIfFarAway()
	{
		Setup s("1/4");
		s.press();
		s.run(10.8);  // two beats and more after the first one
		s.console.log.clear();
		s.press();
		s.run(3);
		QCOMPARE(s.console.log.filter("sub").size(), 2);
		QVERIFY2(s.console.log.first().contains("sub"), qPrintable(s.console.log.first()));  // no correction before it
		QVERIFY2(qAbs(s.lateness(4)) <= 45, qPrintable(QString::number(s.lateness(4))));
	}

	// an effect in a cue is never restarted, but can be adjusted
	void effectInCue()
	{
		Setup s("1/1", "none");
		s.console.running = true;
		s.press();
		s.run(3);
		QVERIFY(s.console.log.filter("sub").isEmpty());
		const double before = s.lateness(1);
		for (int i = 0; i < 4; ++i) s.sync.shift(1 / 16.0);  // a quarter of a beat, 125 ms
		s.run(3);
		QVERIFY2(qAbs(before - s.lateness(1) - 125) <= 35, qPrintable(QString::number(before - s.lateness(1))));
		QVERIFY(s.console.log.filter("sub").isEmpty());
	}

	void tempoChanges()
	{
		Setup s;
		s.press();
		s.run(5);
		// the beats go on from here with the new tempo:
		const double beats = (s.console.now - s.firstBeat) * 2;
		s.tempo = 100;
		s.sync.update();
		s.firstBeat = s.console.now - beats * 0.6;
		s.run(10);
		QVERIFY2(qAbs(s.lateness(1)) <= 25, qPrintable(QString::number(s.lateness(1))));
		// no tempo at all: goes on with the last one
		s.tempo = 0;
		s.run(5);
		QCOMPARE(s.console.bpm, 100.0);
	}

	void tapsKeepTheCount()
	{
		Setup s("1/4");
		s.press();
		s.run(10.55);  // 50 ms after a beat that isn't the first of a bar
		s.sync.markBeat();
		s.firstBeat += 0.05;
		s.run(5);
		QVERIFY2(qAbs(s.lateness(4)) <= 45, qPrintable(QString::number(s.lateness(4))));
	}

	void nothingIsSent()
	{
		Setup s;
		s.sync.setMuted(true);
		s.press();
		s.run(2);
		QVERIFY(s.console.log.isEmpty());
		QVERIFY(!s.sync.isActive());
		s.sync.setMuted(false);
		s.sync.stop();
		s.run(2);
		QVERIFY(s.console.log.isEmpty());
		s.press();
		s.run(2);
		s.sync.setEffect(5);  // nothing is known about this one
		QVERIFY(!s.sync.isActive());
	}

	// whatever interrupts a restart, the effect must not stay switched off
	void interruptedRestart_data()
	{
		QTest::addColumn<QString>("action");
		QTest::addColumn<bool>("follows");
		QTest::newRow("stop") << "stop" << false;
		QTest::newRow("mute") << "mute" << true;
		QTest::newRow("other effect") << "effect" << false;
		QTest::newRow("other submaster") << "submaster" << true;
		QTest::newRow("other way to restart") << "restart" << true;
		QTest::newRow("resync and stop") << "resync" << false;
	}
	void interruptedRestart()
	{
		QFETCH(QString, action); QFETCH(bool, follows);
		Setup s("1/4");
		s.console.running = true;
		s.press();
		QVERIFY(s.runUntilOff());
		if (action == "stop") s.sync.stop();
		if (action == "mute") s.sync.setMuted(true);
		if (action == "effect") s.sync.setEffect(917);
		if (action == "submaster") s.sync.setSubmaster(10);
		if (action == "restart") s.sync.setRestart("none");
		if (action == "resync") { s.sync.start(); s.sync.stop(); }
		// sent at once, because the output may be switched off next:
		QCOMPARE(s.console.log.mid(s.console.log.size() - 2),
				 QStringList({"/eos/user/0/sub/9=1", "/eos/user/0/newcmd=Effect 916 BPM 030 #"}));
		QCOMPARE(s.sync.isActive(), follows);
		s.run(1);
		QVERIFY(s.console.running);  // the pause was long enough
		QCOMPARE(s.console.log.filter("sub").size(), 2);
	}

	// a correction must not leave the effect too fast or too slow
	void interruptedCorrection_data()
	{
		QTest::addColumn<QString>("action");
		QTest::addColumn<double>("beats");
		for (const char* action : {"stop", "mute", "effect"}) {
			QTest::addRow("%s, too fast", action) << action << 0.5;
			QTest::addRow("%s, too slow", action) << action << -0.5;
		}
	}
	void interruptedCorrection()
	{
		QFETCH(QString, action); QFETCH(double, beats);
		Setup s("1/4");
		s.press();
		s.run(6);
		s.sync.shift(beats);
		s.run(0.1);
		QCOMPARE(s.console.bpm, beats > 0 ? 36.0 : 24.0);
		if (action == "stop") s.sync.stop();
		if (action == "mute") s.sync.setMuted(true);
		if (action == "effect") s.sync.setEffect(917);
		const int count = s.console.log.size();
		s.run(5);
		QCOMPARE(s.console.bpm, 30.0);
		QCOMPARE(s.console.log.size(), count);  // nothing is sent afterwards
		if (action != "mute") return;
		// the position is still known, so the rest is corrected now:
		s.sync.setMuted(false);
		s.run(5);
		s.firstBeat -= beats * 0.5;
		QVERIFY2(qAbs(s.lateness(4)) <= 45, qPrintable(QString::number(s.lateness(4))));
	}

	void channelsAreFiltered()
	{
		Setup s;
		s.sync.setChannels(" 1 Thru 4 # Delete / Cue 1 Enter\n");
		QVERIFY(!s.sync.getChannels().contains(QRegularExpression("[#/\\n]")));
	}

	// ------------------------------ In the app ------------------------------

	void preset()
	{
		TestApp app;
		SyncController& sync = TestAccess::sync(app.c);
		const QVariantMap defaults = sync.getState();
		QCOMPARE(sync.isAutomatic(), true);
		EffectSync& effect = *sync.addEffect(916, "1/8");
		effect.setRestart("channels"); effect.setChannels("1 Thru 4");
		sync.addEffect(917, "2/1")->setSubmaster(3);
		sync.setLeadTime(40); sync.setTapMacro(101); sync.setTapDelay(95); sync.setAutomatic(false); sync.setRenewMinutes(5);
		const QVariantMap state = sync.getState();
		QVERIFY(app.c.savePresetAs(app.path("a.s2l")));
		app.c.resetPreset();
		QCOMPARE(sync.getState(), defaults);
		app.c.loadPreset(app.path("a.s2l"));
		QCOMPARE(sync.getState(), state);
		QCOMPARE(app.c.getPresetChangedButNotSaved(), false);
		// presets of older versions don't have it:
		QSettings settings(app.path("a.s2l"), QSettings::IniFormat);
		settings.remove("sync");
		settings.sync();
		app.c.loadPreset(app.path("a.s2l"));
		QCOMPARE(sync.getState(), defaults);
		// or have a single effect:
		settings.setValue("sync/effect", 5);
		settings.setValue("sync/speed", "1/16");
		settings.setValue("sync/submaster", 12);
		settings.setValue("sync/leadTime", 33);
		settings.sync();
		app.c.loadPreset(app.path("a.s2l"));
		QCOMPARE(sync.getCount(), 1);
		QCOMPARE(sync.getEffects().first()->getEffect(), 5.0);
		QCOMPARE(sync.getEffects().first()->getSpeed(), QString("1/16"));
		QCOMPARE(sync.getEffects().first()->getSubmaster(), 12);
		QCOMPARE(sync.getLeadTime(), 33);
	}

	void undo()
	{
		TestApp app;
		connect(&app.c, &MainController::presetChanged, &app.c, &MainController::onPresetChanged);
		SyncController& sync = TestAccess::sync(app.c);
		sync.addEffect(916);
		sync.getEffects().first()->setSpeed("1/8");
		QCOMPARE(app.c.getUndoName(), QString("Effect sync"));
		QTest::qWait(1200);  // quick changes are a single step
		sync.removeEffect(0);
		QCOMPARE(sync.getCount(), 0);
		app.c.undo();
		QCOMPARE(sync.getCount(), 1);
		QCOMPARE(sync.getEffects().first()->getSpeed(), QString("1/8"));
	}

	void remoteControl()
	{
		TestApp app;
		EffectSync& sync = TestAccess::newEffect(app.c);
		sync.setEffect(916); sync.setSubmaster(9); sync.setSpeed("1/1");
		app.c.setBPMOscCommands({"/eos/user/0/newcmd/Effect/916/BPM/<BPM1>/#", "/eos/user/0/newcmd/Effect/91/BPM/<BPM1>/#"});
		app.c.setBPM(120);
		QCOMPARE(app.sent("/eos/").size(), 2);
		TestAccess::mapping(app.c).handleMessage(OSCMessage(oscPacket("/s2l/bpm/resync", 0)));
		QVERIFY(!sync.isActive());
		TestAccess::mapping(app.c).handleMessage(OSCMessage(oscPacket("/s2l/bpm/resync")));
		QVERIFY(sync.isActive());
		QTest::qWait(1200);
		const QStringList sent = app.sent("/eos/");
		QVERIFY2(sent.size() >= 3, qPrintable(sent.join('\n')));
		QCOMPARE(sent.mid(0, 2), QStringList({"/eos/user/0/sub/9=0", "/eos/user/0/sub/9=1"}));
		QVERIFY(sent[2].startsWith("/eos/user/0/newcmd=Effect 916 BPM 0"));
		// the BPM target of the same effect would disturb it, others are still sent:
		app.c.setBPM(121);
		const QStringList targets = app.sent("/eos/user/0/newcmd/");
		QCOMPARE(targets, QStringList{"/eos/user/0/newcmd/Effect/91/BPM/0121/#"});

		app.c.setOscEnabled(false);
		QVERIFY(!sync.isActive());
		app.c.resync();
		QVERIFY(!sync.isActive());
	}

	// the last messages have to be sent before the output is off or the tool is closed
	void interruptedByOutput_data()
	{
		QTest::addColumn<QString>("action");
		for (const char* action : {"output off", "tempo muted", "quit"}) QTest::newRow(action) << action;
	}
	void interruptedByOutput()
	{
		QFETCH(QString, action);
		TestApp app;
		EffectSync& sync = TestAccess::newEffect(app.c);
		sync.setEffect(916); sync.setSubmaster(9); sync.setSpeed("1/1");
		app.c.setBPM(120);
		app.sent("/eos/");
		app.c.resync();
		const QString off = "/eos/user/0/sub/9=0";
		// (QTRY_VERIFY would look too rarely)
		bool isOff = false;
		QElapsedTimer time;
		time.start();
		while (!isOff && time.elapsed() < 3000) { QTest::qWait(1); isOff = app.sent("/eos/").contains(off); }
		QVERIFY(isOff);
		if (action == "output off") app.c.setOscEnabled(false);
		else if (action == "tempo muted") app.c.toggleBPMMute();
		else app.c.onExit();
		QCOMPARE(app.sent("/eos/"), QStringList({"/eos/user/0/sub/9=1", "/eos/user/0/newcmd=Effect 916 BPM 0120 #"}));
	}

	// the socket is closed after EffectSync was destroyed, so this must not reach the controller anymore
	void destroyWhileConnected()
	{
		QTcpServer server;
		QVERIFY(server.listen(QHostAddress::LocalHost));
		int changes = 0;
		{
			TestApp app;
			app.c.initBeforeQmlIsLoaded();  // connects the signals
			app.c.setOscIpAddress("127.0.0.1");
			app.c.setOscEnabled(true);
			app.c.setOscTcpPort(server.serverPort());
			app.c.setUseTcp(true);
			QTRY_VERIFY(app.c.isConnected());
			EffectSync& sync = TestAccess::newEffect(app.c);
			sync.setEffect(916); sync.setSubmaster(9);
			app.c.setBPM(120);
			TestAccess::sync(app.c).start();
			QVERIFY(sync.isActive());
			connect(&app.c, &MainController::isConnectedChanged, [&] { ++changes; });
		}
		QCOMPARE(changes, 0);
	}

	// the button at the console is pressed on the beat, but the message arrives later
	void consoleTaps_data()
	{
		QTest::addColumn<double>("before");  // the previous tempo
		QTest::addColumn<double>("tapped");
		QTest::addColumn<double>("tempo");  // after the BPM range was applied
		QTest::addColumn<QString>("speed");
		QTest::newRow("same tempo") << 120.0 << 120.0 << 120.0 << "1/4";
		QTest::newRow("slower") << 120.0 << 90.0 << 90.0 << "1/4";
		QTest::newRow("faster") << 80.0 << 140.0 << 140.0 << "1/1";
		QTest::newRow("8 lights") << 100.0 << 128.0 << 128.0 << "1/8";
		QTest::newRow("tapped at half speed") << 120.0 << 65.0 << 130.0 << "1/4";
		QTest::newRow("tapped at double speed") << 120.0 << 180.0 << 90.0 << "1/4";
		QTest::newRow("no tempo before") << 0.0 << 110.0 << 110.0 << "1/2";
	}
	void consoleTaps()
	{
		QFETCH(double, before); QFETCH(double, tapped); QFETCH(double, tempo); QFETCH(QString, speed);
		for (double delay : {0.08, 0.2}) {
			for (int taps : {4, 9}) {
				Setup s(speed);
				const int tapDelay = qRound(delay * 1000);
				s.tempo = before;
				s.sync.update();
				s.run(delay);
				s.firstBeat = s.console.now - delay;
				s.sync.markFirstBeat(tapDelay);
				s.sync.start();
				for (int i = 1; i < taps; ++i) {
					s.run(s.firstBeat + i * 60 / tapped + delay - s.console.now, 0.001);
					s.tempo = tempo;
					s.sync.markNextTap(tapDelay);
					s.sync.start();
				}
				s.run(20);
				const double late = s.lateness(s.sync.getBeatsPerCycle());
				QVERIFY(s.console.running);
				QVERIFY2(qAbs(late) <= 45, qPrintable(QString("%1 ms late, %2 taps").arg(late).arg(taps)));
			}
		}
	}

	// a single press while the effect follows moves it to the press, and not to the arrival of the message
	void consoleResync()
	{
		Setup s("1/1");
		s.press();
		s.run(3.2 + 0.08);
		s.firstBeat = s.console.now - 0.08;
		s.sync.markFirstBeat(80);
		s.sync.start();
		s.run(5);
		QVERIFY2(qAbs(s.lateness(1)) <= 20, qPrintable(QString::number(s.lateness(1))));
	}

	void consoleMacro()
	{
		TestApp app;
		SyncController& all = TestAccess::sync(app.c);
		EffectSync& sync = TestAccess::newEffect(app.c);
		QCOMPARE(all.getTapMacro(), 0);
		QCOMPARE(all.getTapDelay(), 80);
		QSignalSpy tapped(&app.c, &MainController::consoleTapped);
		auto receive = [&](const QString& path, int argument = -1) {
			TestAccess::mapping(app.c).handleMessage(OSCMessage(oscPacket(path, argument))); };
		receive("/eos/out/event/macro/0");
		receive("/eos/out/event/macro/101");
		QCOMPARE(tapped.count(), 0);  // none is chosen

		sync.setEffect(916); sync.setSubmaster(9); sync.setSpeed("1/1");
		all.setTapMacro(101);
		app.c.setAutoBpm(false);
		app.c.setBPM(100);
		receive("/eos/out/event/macro/10");
		receive("/eos/out/event/macro/1011");
		QCOMPARE(tapped.count(), 0);

		// one press is a resync and keeps the tempo:
		receive("/eos/out/event/macro/101");
		receive("/eos/out/event/macro/101");  // the same one again
		QCOMPARE(tapped.count(), 1);
		QVERIFY(sync.isActive());
		QCOMPARE(app.c.getBPM(), 100.f);
		// more of them tap the tempo:
		for (int i = 0; i < 3; ++i) { QTest::qWait(500); receive("/eos/out/event/macro/101"); }
		QCOMPARE(tapped.count(), 4);
		QVERIFY2(qAbs(app.c.getBPM() - 120) < 8, qPrintable(QString::number(app.c.getBPM())));

		// it doesn't start anything while the output is off, and the address does the same as the macro:
		app.c.setOscEnabled(false);
		QTest::qWait(2100);
		app.sent();
		receive("/s2l/bpm/tap_resync", 0);
		QCOMPARE(tapped.count(), 4);
		receive("/s2l/bpm/tap_resync", 1);
		QCOMPARE(tapped.count(), 5);
		QVERIFY(!sync.isActive());
	}

	// a single press must not switch off Auto BPM, tapping does
	void consoleTapKeepsAutoBpm()
	{
		TestApp app;
		app.c.setAutoBpm(true);
		app.c.tapFromConsole();
		QVERIFY(app.c.getAutoBpm());
		QTest::qWait(500);
		app.c.tapFromConsole();
		QVERIFY(!app.c.getAutoBpm());
		QVERIFY(app.c.getBPM() > 0);
	}

	// without a tempo, Resync is tapped
	void tapWithResync()
	{
		TestApp app;
		EffectSync& sync = TestAccess::newEffect(app.c);
		sync.setEffect(916); sync.setSubmaster(9);
		app.c.resync();
		QVERIFY(!sync.isActive());
		for (int i = 0; i < 3; ++i) { QTest::qWait(500); app.c.resync(); QVERIFY(sync.isActive()); }
		QVERIFY2(qAbs(app.c.getBPM() - 120) < 8, qPrintable(QString::number(app.c.getBPM())));
	}

	// ------------------------------ Beat of the music ------------------------------

	void tracker()
	{
		BeatTracker t;
		double now = 50, bpm = 120, start = 0;  // a beat is at "start"
		auto beat = [&](double lateness = 0, double clarity = 8) {
			BPMDetector::Beat b;
			b.bpm = bpm;
			b.age = std::fmod(now - start, 60 / bpm) - lateness;
			b.clarity = clarity;
			now += 0.25;
			return t.add(now - 0.25, b);
		};
		auto error = [&] { const double x = t.getBeats(now) - (now - start) * bpm / 60; return x - std::round(x); };
		// it needs some results that fit together:
		for (int i = 0; i < 3; ++i) QCOMPARE(int(beat()), int(BeatTracker::Nothing));
		QVERIFY(!t.isLocked());
		QCOMPARE(int(beat()), int(BeatTracker::Found));
		QVERIFY(qAbs(error()) < 0.01);
		// jitter is smoothed:
		for (int i = 0; i < 40; ++i) QCOMPARE(int(beat(i % 2 ? 0.02 : -0.02)), int(BeatTracker::Nothing));
		QVERIFY(qAbs(error()) < 0.02);
		// a break and single wrong results change nothing:
		for (int i = 0; i < 40; ++i) QCOMPARE(int(beat(0.25, 1)), int(BeatTracker::Nothing));
		for (int i = 0; i < 5; ++i) QCOMPARE(int(beat(0.25)), int(BeatTracker::Nothing));
		QVERIFY(qAbs(error()) < 0.02);
		// another song:
		bpm = 97; start = 0.3;
		int count = 0;
		while (beat() != BeatTracker::Moved) QVERIFY(++count < 12);
		QVERIFY(qAbs(error()) < 0.01);
		// after a press between the beats it stays there:
		t.moveByHalf();
		for (int i = 0; i < 40; ++i) QCOMPARE(int(beat()), int(BeatTracker::Nothing));
		QVERIFY(qAbs(qAbs(error()) - 0.5) < 0.01);
	}

	void automatic()
	{
		Music m;
		m.run(3);
		QVERIFY(!m.sync.isActive());
		QVERIFY(m.sync.getStatus().contains("tempo"));
		QVERIFY(m.log.isEmpty());

		// nobody has to press anything:
		m.tempo = 126.4;
		m.run(4);
		QCOMPARE(m.sync.getActiveEffects(), QList<double>({916, 917}));
		QVERIFY(m.log.contains("/eos/user/0/sub/8=1") && m.log.contains("/eos/user/0/sub/9=1"));
		QCOMPARE(m.sync.getStatus(), QString("On the beat of the music"));
		m.run(4);
		QVERIFY2(qAbs(m.lateness(m.start, true)) < 30, qPrintable(QString::number(m.lateness(m.start, true))));

		// a press chooses the first beat, and doesn't have to be exact:
		const double beat = 60 / m.bpm;
		const double first = m.start + std::ceil((m.console.now + 1 - m.start) / beat) * beat;
		m.run(first + 0.07 - m.console.now);
		m.sync.markFirstBeat();
		m.sync.start();
		m.run(8);
		QVERIFY2(qAbs(m.lateness(first, false)) < 30, qPrintable(QString::number(m.lateness(first, false))));

		// between two beats, it moves all of them:
		const double off = first + 40.5 * beat;
		m.run(off - m.console.now);
		m.sync.markFirstBeat();
		m.sync.start();
		m.run(10);
		QVERIFY2(qAbs(m.lateness(off, false)) < 30, qPrintable(QString::number(m.lateness(off, false))));

		// another song:
		m.bpm = 98; m.tempo = 98; m.start = m.console.now + 0.2;
		m.run(12);
		QVERIFY2(qAbs(m.lateness(m.start, true)) < 30, qPrintable(QString::number(m.lateness(m.start, true))));
	}

	void automaticStops()
	{
		Music m;
		m.tempo = m.bpm;
		m.run(4);
		QVERIFY(m.sync.isActive());
		// after the output was off, it starts again:
		m.sync.stop();
		m.output = false;
		m.run(2);
		QVERIFY(!m.sync.isActive());
		m.output = true;
		m.run(1);
		QVERIFY(m.sync.isActive());
		// but not after Stop, until the next press:
		m.sync.hold();
		m.run(3);
		QVERIFY(!m.sync.isActive());
		QVERIFY(m.sync.getStatus().contains("Stopped"));
		m.sync.markFirstBeat(); m.sync.start();
		m.run(3);
		QVERIFY(m.sync.isActive());
		// a new effect joins by itself, but only if it is complete:
		EffectSync* effect = m.sync.addEffect(918);
		m.run(1);
		QVERIFY(!effect->isActive());
		QCOMPARE(effect->getStatus(), QString("Not set up"));
		effect->setSubmaster(7);
		m.run(1);
		QVERIFY(effect->isActive());
		// without the automatic nothing starts:
		m.sync.stop();
		m.sync.setAutomatic(false);
		m.run(4);
		QVERIFY(!m.sync.isActive());
		QCOMPARE(m.sync.getStatus(), QString("Press Resync on the first beat"));
	}

	// the restart against the drift comes at the beginning of a cycle, and only then
	void renew()
	{
		Setup s("1/4");
		s.sync.setRenewTime(60);
		s.press();
		s.run(59);
		const QString off = "/eos/user/0/sub/9=0", on = "/eos/user/0/sub/9=1";
		QCOMPARE(s.console.log.count(on), 1);
		s.run(7);
		QCOMPARE(s.console.log.count(off), 2);
		QCOMPARE(s.console.log.count(on), 2);
		QVERIFY2(qAbs(s.lateness(4)) <= 20, qPrintable(QString::number(s.lateness(4))));
		s.run(50);
		QCOMPARE(s.console.log.count(on), 2);
		s.sync.setRenewTime(0);
		s.run(100);
		QCOMPARE(s.console.log.count(on), 2);
	}

	void addFromTempoMessages()
	{
		TestApp app;
		SyncController& sync = TestAccess::sync(app.c);
		sync.addEffect(902);
		const QStringList messages{"/eos/user/0/newcmd/Effect/901/BPM/<BPM1-4>/#", "/eos/user/0/newcmd/Effect/902/BPM/<BPM1>/#",
			"/eos/user/0/newcmd/Effect/903/BPM/<BPM2>/#", "/eos/user/0/newcmd/Effect/904/BPM/<BPM32>/#", "/effects/bpm/5=<BPM1>"};
		QCOMPARE(sync.addFromMessages(messages, true), 2);
		QCOMPARE(sync.getCount(), 1);
		QCOMPARE(sync.addFromMessages(messages), 2);
		QCOMPARE(sync.getEffects()[1]->getEffect(), 901.0);
		QCOMPARE(sync.getEffects()[1]->getSpeed(), QString("1/4"));
		QCOMPARE(sync.getEffects()[2]->getSpeed(), QString("2/1"));
		QCOMPARE(sync.addFromMessages(messages), 0);
	}
};

SOUND2LIGHT_TEST_MAIN(TestSync)
#include "tst_sync.moc"

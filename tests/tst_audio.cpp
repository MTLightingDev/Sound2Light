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

// The complete way from recorded audio samples to OSC messages
#include "TestApp.h"
#include "TestSignal.h"

#include <cmath>

#include <QtMath>

class TestAudio : public QObject
{
	Q_OBJECT

	enum Format { Int16Mono, Int32Stereo, FloatStereo };
	static const int RATE = 44100;

	std::unique_ptr<TestApp> m_app;
	MainController& c() { return m_app->c; }
	QAudioFormat m_format;
	qint64 m_sample = 0;

	void setFormat(int format)
	{
		m_format.setCodec("audio/pcm");
		m_format.setSampleRate(RATE);
		m_format.setByteOrder(QAudioFormat::LittleEndian);
		m_format.setChannelCount(format == Int16Mono ? 1 : 2);
		m_format.setSampleSize(format == Int16Mono ? 16 : 32);
		m_format.setSampleType(format == FloatStereo ? QAudioFormat::Float : QAudioFormat::SignedInt);
	}

	template<typename T> void append(QByteArray& data, T value)
	{
		for (int i = 0; i < m_format.channelCount(); ++i) data.append(reinterpret_cast<const char*>(&value), sizeof(T));
	}

	// plays a signal (time in seconds -> -1...1) faster than in reality, with 20 updates per second of audio
	void play(double seconds, const std::function<double(double)>& signal)
	{
		const int blockSize = RATE / 20;
		for (int block = 0; block < seconds * 20; ++block) {
			QByteArray data;
			for (int i = 0; i < blockSize; ++i) {
				double value = signal(double(m_sample++) / RATE);
				if (m_format.sampleType() == QAudioFormat::Float) append(data, float(value));
				else if (m_format.sampleSize() == 16) append(data, qint16(value * 32000));
				else append(data, qint32(value * 2.1e9));
			}
			TestAccess::record(c(), m_format, data);
			c().updateFFT();
			c().updateBPM();
			QTest::qWait(2);  // let the timers of the triggers run
		}
	}

	// plays a test signal from the given sample on, faster than in reality
	void playTestSignal(TestSignal::Type type, double seconds)
	{
		const int blockSize = RATE / 20;
		for (int block = 0; block < seconds * 20; ++block) {
			QVector<qreal> data(blockSize);
			for (qreal& value : data) value = TestSignal::sampleAt(type, m_sample++);
			TestAccess::buffer(c())->putSamples(data, 1);
			c().updateFFT();
			c().updateBPM();
			QTest::qWait(2);
		}
	}

	void playSilence(double seconds) { play(seconds, [](double) { return 0.0; }); }
	void playTone(double seconds, int frequency)
	{
		play(seconds, [=](double t) { return 0.5 * qSin(2 * M_PI * frequency * t); });
	}

private slots:
	void init()
	{
		m_app.reset(new TestApp);
		m_sample = 0;
		setFormat(Int16Mono);
		c().setAgcEnabled(true);
		c().setAutoBpm(false);
		c().setWaveformVisible(false);
	}
	void cleanup() { m_app.reset(); }

	// a tone must only activate the band it belongs to
	void tones_data()
	{
		QTest::addColumn<int>("format");
		QTest::addColumn<int>("frequency");
		QTest::addColumn<QString>("band");
		const QList<QPair<int, QString>> tones{{80, "bass"}, {400, "loMid"}, {1000, "hiMid"}, {5000, "high"}};
		const char* names[] = {"16 bit mono", "32 bit stereo", "float stereo"};
		for (int format : {Int16Mono, Int32Stereo, FloatStereo}) {
			for (auto& tone : tones) QTest::addRow("%d Hz, %s", tone.first, names[format]) << format << tone.first << tone.second;
		}
	}

	void tones()
	{
		QFETCH(int, format);
		QFETCH(int, frequency);
		QFETCH(QString, band);
		setFormat(format);
		QMap<QString, TriggerGuiController*> bands{{"bass", c().m_bassController}, {"loMid", c().m_loMidController},
			{"hiMid", c().m_hiMidController}, {"high", c().m_highController}};
		for (const QString& name : bands.keys()) {
			bands[name]->setOnMessage("/t/" + name + "/on");
			bands[name]->setOffMessage("/t/" + name + "/off");
		}
		playSilence(1);
		QCOMPARE(m_app->sent(), QStringList());
		playTone(1.5, frequency);
		QCOMPARE(m_app->sent(), QStringList("/t/" + band + "/on"));
		playSilence(1);
		QCOMPARE(m_app->sent(), QStringList("/t/" + band + "/off"));
	}

	void levelMessage()
	{
		c().m_bassController->setLevelMessage("/t/level=");
		c().m_bassController->setMinLevelValue(0);
		c().m_bassController->setMaxLevelValue(1);
		playSilence(1);
		m_app->sent();
		playTone(2, 80);
		QStringList messages = m_app->sent();
		QVERIFY(messages.size() > 1);
		QCOMPARE(messages.last(), QString("/t/level=1.000"));
	}

	// a light must not stay at its last level after the messages were stopped
	void levelIsReleased_data()
	{
		QTest::addColumn<QString>("action");
		for (const char* name : {"mute", "toggle", "output", "quit"}) QTest::newRow(name) << name;
	}

	void levelIsReleased()
	{
		QFETCH(QString, action);
		auto* bass = c().m_bassController;
		bass->setLevelMessage("/t/level=");
		bass->setMinLevelValue(0.2);
		bass->setMaxLevelValue(0.9);
		auto stop = [&](bool value) {
			if (action == "mute") TestAccess::bass(c()).setMute(value);
			else if (action == "toggle") TestAccess::bass(c()).toggleMute();
			else if (action == "output") c().setOscEnabled(!value);
			else c().onExit();
		};
		playSilence(1);
		playTone(2, 80);
		QCOMPARE(m_app->sent().last(), QString("/t/level=0.900"));
		stop(true);
		if (action != "quit") playTone(0.5, 80);
		QCOMPARE(m_app->sent(), QStringList("/t/level=0.200"));
		if (action == "quit") return;
		stop(false);
		playTone(0.5, 80);  // a steady level is sent again
		QCOMPARE(m_app->sent().value(0), QString("/t/level=0.900"));
	}

	void levelTargetIsChanged()
	{
		auto* bass = c().m_bassController;
		bass->setLevelMessage("/t/a=");
		playSilence(1);
		playTone(2, 80);
		m_app->sent();
		bass->setLevelMessage("/t/b=");
		playTone(0.5, 80);
		QStringList messages = m_app->sent();
		QCOMPARE(messages.value(0), QString("/t/a=0.000"));
		QCOMPARE(messages.value(1), QString("/t/b=1.000"));
		playSilence(5);
		m_app->sent();
		c().onExit();  // it is at the minimum already
		QCOMPARE(m_app->sent(), QStringList());
	}

	void tempo_data()
	{
		QTest::addColumn<int>("bpm");
		for (int bpm : {90, 120, 128}) QTest::addRow("%d BPM", bpm) << bpm;
	}

	void tempo()
	{
		QFETCH(int, bpm);
		c().setBPMOscCommands({"/t/bpm=<BPM1>"});
		c().setAutoBpm(true);
		play(20, [=](double t) {  // kick drum
			double beat = fmod(t, 60.0 / bpm);
			return 0.8 * qExp(-beat * 18) * qSin(2 * M_PI * 60 * beat) + 0.1 * qExp(-beat * 200) * qSin(2 * M_PI * 4000 * beat);
		});
		QStringList messages = m_app->sent();
		QVERIFY(!messages.isEmpty());
		int sent = messages.last().section('=', 1).toInt();
		QVERIFY2(qAbs(sent - bpm) <= 1, qPrintable(messages.last()));
	}

	void testSignalTempo_data()
	{
		QTest::addColumn<int>("type");
		QTest::addColumn<int>("bpm");
		QTest::addRow("metronome") << int(TestSignal::Metronome) << TestSignal::METRONOME_BPM;
		QTest::addRow("music") << int(TestSignal::Music) << TestSignal::MUSIC_BPM;
	}

	// the right tempo must be found, and kept while the instruments change and during the silence
	void testSignalTempo()
	{
		QFETCH(int, type);
		QFETCH(int, bpm);
		c().setBPMOscCommands({"/t/bpm=<BPM1>"});
		c().setAutoBpm(true);
		playTestSignal(TestSignal::Type(type), 45);  // more than one round of the music
		const QStringList messages = m_app->sent();
		QVERIFY(!messages.isEmpty());
		for (const QString& message : messages) {
			QVERIFY2(qAbs(message.section('=', 1).toInt() - bpm) <= 1, qPrintable(messages.join(' ')));
		}
	}

	// the beats must be found where they are in the signal, also while the instruments change
	void testSignalBeats_data() { testSignalTempo_data(); }
	void testSignalBeats()
	{
		QFETCH(int, type);
		QFETCH(int, bpm);
		c().setAutoBpm(true);
		int found = 0;
		for (int second = 0; second < 34; ++second) {
			playTestSignal(TestSignal::Type(type), 1);
			const BPMDetector::Beat beat = TestAccess::findBeat(c());
			if (second < 10) continue;
			++found;
			const double beats = (double(m_sample) / RATE - beat.age) * bpm / 60;
			const double late = (beats - std::round(beats)) * 60000 / bpm;
			QVERIFY2(qAbs(late) <= 15, qPrintable(QString("%1 ms at %2 s").arg(late).arg(second)));
			QVERIFY2(qAbs(beat.bpm - bpm) < 0.6, qPrintable(QString::number(beat.bpm)));
			QVERIFY2(beat.clarity > 3, qPrintable(QString::number(beat.clarity)));
		}
		QCOMPARE(found, 24);
	}

	// noise and silence have no beat
	void noBeats()
	{
		c().setAutoBpm(true);
		play(12, [](double) { return 0.3 * (qrand() / double(RAND_MAX) * 2 - 1); });
		QVERIFY(TestAccess::findBeat(c()).clarity < 2);
		playSilence(12);
		QVERIFY(TestAccess::findBeat(c()).clarity < 2);
	}

	// every four bars of the music, one more trigger must react
	void testSignalBands()
	{
		const QList<QPair<QString, TriggerGuiController*>> bands{{"bass", c().m_bassController},
			{"loMid", c().m_loMidController}, {"hiMid", c().m_hiMidController}, {"high", c().m_highController}};
		for (auto& band : bands) band.second->setOnMessage("/t/" + band.first);
		const double bar = 4 * 60.0 / TestSignal::MUSIC_BPM;
		QStringList expected;
		for (int part = 0; part < 4; ++part) {
			expected << "/t/" + bands[part].first;
			playTestSignal(TestSignal::Music, 4 * bar);
			QStringList active = m_app->sent();
			active.removeDuplicates();
			active.sort();
			QStringList sorted = expected;
			sorted.sort();
			QCOMPARE(active, sorted);
		}
	}

	// the silence at the end of the music must be long enough for the default delay of the silence trigger
	void testSignalSilence()
	{
		TriggerGuiController* silence = c().m_silenceController;
		playTestSignal(TestSignal::Music, 16 * 4 * 60.0 / TestSignal::MUSIC_BPM);
		QVERIFY(silence->getCurrentLevel() < silence->getThreshold());
		int blocks = 0;
		for (int i = 0; i < 4 * 20; ++i) {
			playTestSignal(TestSignal::Music, 0.05);
			blocks = (silence->getCurrentLevel() >= silence->getThreshold()) ? blocks + 1 : 0;
			if (blocks / 20.0 > silence->getOnDelay()) return;
		}
		QFAIL("too short");
	}

	// test signals are used like devices, but not remembered
	void testSignalInput()
	{
		AudioInputInterface& input = TestAccess::audioInput(c());
		TestAccess::setInputName(c(), "Line In");
		for (const QString& name : TestSignal::names()) {
			QVERIFY(c().getAvailableInputs().contains(name));
			c().setInputByName(name);
			QCOMPARE(c().getActiveInputName(), name);
			QVERIFY(input.isOpen());
			QCOMPARE(input.getInputNameToSave(), QString("Line In"));

			// arrives at the speed of real audio:
			const qint64 before = TestAccess::buffer(c())->getNumPutSamples();
			QElapsedTimer clock;
			clock.start();
			QTest::qWait(500);
			const double seconds = clock.nsecsElapsed() / 1e9;
			const double played = double(TestAccess::buffer(c())->getNumPutSamples() - before) / RATE;
			QVERIFY2(qAbs(played - seconds) < 0.1, qPrintable(QString("%1 s in %2 s").arg(played).arg(seconds)));
		}

		c().setInputByName("a device");  // stops the test signal
		const qint64 before = TestAccess::buffer(c())->getNumPutSamples();
		QTest::qWait(50);
		QCOMPARE(TestAccess::buffer(c())->getNumPutSamples(), before);
		QVERIFY(!input.isOpen());
	}
};

SOUND2LIGHT_TEST_MAIN(TestAudio)
#include "tst_audio.moc"

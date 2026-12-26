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
};

SOUND2LIGHT_TEST_MAIN(TestAudio)
#include "tst_audio.moc"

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

// Takes the screenshots for the Microsoft Store and the README, with generated music as audio input.
// Usage: see packaging/windows/store/make.sh
#include "TestApp.h"

#include <QPainter>
#include <QQuickItemGrabResult>
#include <QtMath>

static const int RATE = 44100;

// A simple four-on-the-floor beat at 124 BPM with bass, chords, melody and hi-hat
static double music(double t)
{
	const double beatLength = 60.0 / 124;
	double beat = fmod(t, beatLength), half = fmod(t, beatLength / 2);
	int bar = int(t / (4 * beatLength)) % 4;
	static const double roots[] = {55, 65.41, 49, 73.42};
	auto tone = [&](double f) { return qSin(2 * M_PI * f * t); };
	double value = 0.6 * qExp(-beat * 14) * qSin(2 * M_PI * (52 + 60 * qExp(-beat * 40)) * beat);
	value += 0.16 * tone(roots[bar] * 2) * (1 - qExp(-half * 30));
	for (double f : {4.0, 5.0, 6.0, 8.0, 12.0}) value += 0.05 * tone(roots[bar] * f) * (0.4 + qExp(-half * 5));
	for (double f : {16.0, 20.0, 24.0, 32.0}) value += 0.03 * tone(roots[bar] * f) * qExp(-half * 7);
	double noise = qrand() / double(RAND_MAX) * 2 - 1;
	double hat = fmod(t + beatLength / 2, beatLength);
	value += 0.12 * noise * qExp(-hat * 35) + 0.02 * noise;
	return qBound(-1.0, value, 1.0);
}

static QImage grabItem(QQuickItem* item)
{
	const qreal ratio = item->window()->effectiveDevicePixelRatio();
	auto result = item->grabToImage((QSizeF(item->width(), item->height()) * ratio).toSize());
	if (!result) qFatal("nothing to grab");
	QSignalSpy ready(result.data(), &QQuickItemGrabResult::ready);
	if (!ready.wait()) qFatal("could not grab the window");
	return result->image();
}

struct Studio
{
	TestApp app;
	MainController& c = app.c;
	QQuickWindow* window = nullptr;
	QAudioFormat format;
	qint64 sample = 0;

	Studio()
	{
		format.setCodec("audio/pcm");
		format.setSampleRate(RATE);
		format.setChannelCount(1);
		format.setSampleSize(16);
		format.setSampleType(QAudioFormat::SignedInt);
		format.setByteOrder(QAudioFormat::LittleEndian);
		c.initBeforeQmlIsLoaded();
		c.setUseTcp(false);
		c.setOscIpAddress("127.0.0.1");
		// not the usual ports, an ETCnomad on this computer would obey the messages:
		c.setOscUdpTxPort(48001);
		c.setOscUdpRxPort(48000);
		TestAccess::setInputName(c, "Line In");
		setupShow();
				app.engine->load(QUrl("qrc:/qml/main.qml"));
		window = qobject_cast<QQuickWindow*>(app.engine->rootObjects().value(0));
		if (!window) qFatal("main window could not be loaded");
		window->setGeometry(0, 0, 1440, 810);
		QTest::qWait(200);
		c.savePresetAs(app.path("Friday Show.s2l"));
	}

	void setupShow()
	{
		const QString user = "/eos/user/<USER>/";
		c.setConsoleType("Eos");
		c.setAgcEnabled(true);
		c.m_bassController->setOscMessages(user + "sub/1/fire=1.0", user + "sub/1/fire=0.0", "", 0, 1, "Bump Sub 1");
		c.m_bassController->setMidFreq(70);
		c.m_bassController->setMaxHold(0.2);
		c.m_loMidController->setOscMessages("", "", user + "sub/2=", 0, 1, "Submaster 2");
		c.m_loMidController->setThreshold(0.45);
		c.m_hiMidController->setOscMessages("", "", user + "chan/21=", 0, 100, "Channel 21");
		c.m_hiMidController->setThreshold(0.35);
		c.m_highController->setOscMessages(user + "macro/fire=5", "", "", 0, 1, "Macro 5");
		c.m_highController->setThreshold(0.12);
		c.m_highController->setMidFreq(8000);
		c.m_envelopeController->setOscMessages("", "", user + "sub/10=", 0, 1, "Submaster 10");
		c.m_silenceController->setOscMessages(user + "cue/1/99/fire", "", "", 0, 1, "Cue 99");
		c.setBPMOscCommands({QString("/eos/user/0/newcmd/Effect/901/BPM/<BPM1>/#"), QString("/eos/user/0/newcmd/Effect/902/BPM/<BPM2>/#")});
		c.setWaveformVisible(true);
		c.setAutoBpm(true);
	}

	void play(double seconds)
	{
		for (int block = 0; block < seconds * 20; ++block) {
			QByteArray data;
			for (int i = 0; i < RATE / 20; ++i) {
				qint16 value = qint16(music(double(sample++) / RATE) * 30000);
				data.append(reinterpret_cast<const char*>(&value), 2);
			}
			TestAccess::record(c, format, data);
			c.updateFFT();
			c.updateBPM();
			QTest::qWait(8);
		}
	}

	// moves the audio on until the kick drum is loud, so that the triggers are lit
	QImage grab()
	{
		const double beatLength = 60.0 / 124;
		while (true) {
			play(0.05);
			double beat = fmod(double(sample) / RATE, beatLength);
			if (beat > 0.05 && beat < 0.11 && c.m_bassController->getActive()) break;
		}
		QTest::qWait(60);
		return grabItem(window->contentItem());
	}

	// a dialog is a window of its own, so it is drawn at the center of the main window as on the screen, or beside a column
	QImage grabWith(const QString& name, QSize size, const QString& property = QString(), const QVariant& value = QVariant(),
					const std::function<void(QObject*)>& prepare = nullptr, QQuickItem* column = nullptr)
	{
		QString url = "qrc:/qml/" + name + ".qml";
		c.openDialog(url, property, value);
		QTest::qWait(200);
		QObject* dialog = TestAccess::dialogs(c).value(url);
		QQuickItem* content = contentItem(dialog);
		if (!content) qFatal("dialog could not be opened");
		content->window()->resize(size);
		content->setSize(size);
		if (prepare) prepare(dialog);
		QImage image = grab();
		QTest::qWait(200);
		QImage front = grabItem(content);
		const qreal ratio = window->effectiveDevicePixelRatio();
		image.setDevicePixelRatio(1);
		front.setDevicePixelRatio(1);
		QRect target(QPoint((image.width() - front.width()) / 2, (image.height() - front.height()) / 2), front.size());
		if (column) {  // like MainController::getPositionBeside(), but not limited by the small offscreen screen
			QQuickItem* row = column->property("sendsItem").value<QQuickItem*>();
			const QPointF position(column->mapToScene(QPointF(column->width() + 8, 0)).x(), row->mapToScene(QPointF(0, -8)).y());
			target.moveTopLeft((position * ratio).toPoint() - QPoint(0, front.height()));
		}
		QPainter painter(&image);
		painter.setRenderHint(QPainter::Antialiasing);
		painter.setPen(Qt::NoPen);
		for (int i = 24; i > 0; --i) {  // shadow
			painter.setBrush(QColor(0, 0, 0, 10));
			int m = int(i * ratio);
			painter.drawRoundedRect(target.adjusted(-m, -m / 2, m, m), m, m);
		}
		painter.fillRect(target.adjusted(-2, -2, 2, 2), QColor(110, 110, 110));
		painter.drawImage(target, front);
		c.dialogIsClosed(dialog);
		QTest::qWait(50);
		return image;
	}
};

int main(int argc, char** argv)
{
	QApplication application(argc, argv);
	QTemporaryDir settingsDir;
	prepareTests(settingsDir);
	if (argc != 2) qFatal("usage: screenshots <folder>");
	QDir folder(argv[1]);
	auto save = [&](const QImage& image, const char* name) {
		if (!image.convertToFormat(QImage::Format_RGB888).save(folder.filePath(name))) qFatal("could not save %s", name);
	};
	Studio studio;
	studio.play(14);  // until the tempo is found
	save(studio.grab(), "1-main-window.png");
	const QVariant bass = triggerColumn(*studio.app.engine, "Bass");
	save(studio.grabWith("OscMessageDialog", {400, 340}, "trigger", bass, nullptr, qobject_cast<QQuickItem*>(bass.value<QObject*>())), "2-osc-message.png");
	save(studio.grabWith("BPMOscMessageDialog", {380, 600}), "3-bpm-targets.png");
	save(studio.grabWith("OscLogDialog", {700, 500}), "4-osc-monitor.png");
	QMetaObject::invokeMethod(findItem(studio.window->contentItem(), [](QQuickItem* i) {
		return i->property("text").toString() == "Show all values"; }), "clicked");
	QTest::qWait(200);
	save(studio.grab(), "5-details.png");
	return 0;
}

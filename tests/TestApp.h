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

#ifndef TESTAPP_H
#define TESTAPP_H

#include "MainController.h"
#include "QAudioInputWrapper.h"
#include "TriggerGenerator.h"
#include "TriggerGuiController.h"

#include <QApplication>
#include <QBuffer>
#include <QQmlContext>
#include <QStandardPaths>
#include <QTemporaryDir>
#include <QtTest>

#include <functional>
#include <memory>

// Gives the tests access to a few internals (it is a friend of these classes).
struct TestAccess
{
	static OSCMapping& mapping(MainController& c) { return c.m_oscMapping; }
	static QMap<QString, QObject*>& dialogs(MainController& c) { return c.m_dialogs; }
	static SyncController& sync(MainController& c) { return c.m_effectSync; }
	static EffectSync& newEffect(MainController& c) { return *c.m_effectSync.addEffect(); }
	static BPMDetector::Beat findBeat(MainController& c) { return c.m_bpm.findBeat(); }
	static TriggerGenerator& bass(MainController& c) { return *c.m_bass; }
	static ConsoleFinder& consoleFinder(MainController& c) { return c.m_consoleFinder; }
	static ConnectionCheck& connectionCheck(MainController& c) { return c.m_connectionCheck; }
	static void setModified(MainController& c, bool value) { c.m_presetChangedButNotSaved = value; }
	static void setTappedBpm(MainController& c, float value) { c.m_bpmTap.restoreBpm(value); }
	static float tappedBpm(MainController& c) { return c.m_bpmTap.getBpm(); }
	static void gain(MainController& c, qreal value) { c.m_fft.getScaledSpectrum().setGain(value); }  // like Auto Gain
	static void setTrash(MainController& c, const std::function<bool(const QString&)>& moveToTrash) { c.m_moveToTrash = moveToTrash; }
	static bool autosaveIsScheduled(MainController& c) { return c.m_autosaveTimer.isActive(); }
	static bool bpmTimerIsActive(MainController& c) { return c.m_bpmUpdatetimer.isActive(); }

	static void setInputName(MainController& c, const QString& name)
	{
		auto* input = static_cast<QAudioInputWrapper*>(c.m_audioInput);
		input->m_activeInputName = input->m_deviceName = name;
	}

	// replaces the audio input, the app takes ownership
	static void setAudioInput(MainController& c, AudioInputInterface* input)
	{
		delete c.m_audioInput;
		c.m_audioInput = input;
	}
	static AudioInputInterface& audioInput(MainController& c) { return *c.m_audioInput; }
	static MonoAudioBuffer* buffer(MainController& c) { return &c.m_buffer; }

	// passes audio data to the app as if it was recorded
	static void record(MainController& c, const QAudioFormat& format, const QByteArray& data)
	{
		auto* input = static_cast<QAudioInputWrapper*>(c.m_audioInput);
		QBuffer device;
		device.setData(data);
		device.open(QIODevice::ReadOnly);
		input->m_actualAudioFormat = format;
		input->m_audioIODevice = &device;
		input->audioDataReady();
		input->m_audioIODevice = nullptr;
	}

	// number of connections of the timers that drive the analysis
	static QList<int> updateConnections(MainController& c)
	{
		struct Timer : QTimer { using QObject::receivers; };
		auto count = [](QTimer& t) { return (t.*(&Timer::receivers))(SIGNAL(timeout())); };
		return {count(c.m_fftUpdateTimer), count(c.m_bpmUpdatetimer)};
	}
};

// A complete app without main window. It sends to an unused local UDP port.
struct TestApp
{
	std::unique_ptr<QQmlApplicationEngine> engine{new QQmlApplicationEngine};
	std::unique_ptr<MainController> controller{new MainController(engine.get())};
	MainController& c = *controller;
	QTemporaryDir dir;

	TestApp()
	{
		TestAccess::setTrash(c, [](const QString& file) { return QFile::remove(file); });  // not the one of the user
		c.setUseTcp(false);
		c.setOscIpAddress("127.0.0.1");
		c.setOscUdpTxPort(48001);
		c.setOscUdpRxPort(0);  // any free port
		c.setOscEnabled(true);
		c.enableOscLogging(true, true);
		engine->rootContext()->setContextProperty("controller", &c);
	}

	~TestApp()
	{
		qDeleteAll(TestAccess::dialogs(c));  // an open modal dialog would block the next test
		TestAccess::dialogs(c).clear();
		engine.reset();  // the user interface uses the controller
	}

	// returns the messages sent since the last call that start with the prefix, oldest first
	QStringList sent(const QString& prefix = "/t/")
	{
		QStringList result;
		for (const QString& line : c.getOscLog()) {
			int index = line.indexOf("[Out] " + prefix);
			if (index >= 0) result.prepend(line.mid(index + 6));
		}
		c.clearOscLog();
		return result;
	}

	QString path(const QString& name) const { return dir.filePath(name); }
};

// creates an OSC packet with an optional float argument
inline QByteArray oscPacket(const QString& path, int argument = -1)
{
	QByteArray data = path.toLatin1() + '\0';
	while (data.size() % 4) data += '\0';
	if (argument < 0) return data + QByteArray(",\0\0\0", 4);
	return data + QByteArray(",f\0\0", 4) + (argument ? QByteArray("\x3f\x80\0\0", 4) : QByteArray(4, '\0'));
}

inline QQuickItem* findItem(QQuickItem* item, const std::function<bool(QQuickItem*)>& matches)
{
	if (!item || matches(item)) return item;
	for (QQuickItem* child : item->childItems()) {
		if (QQuickItem* result = findItem(child, matches)) return result;
	}
	return nullptr;
}

inline QQuickItem* contentItem(QObject* dialog)
{
	return dialog ? qobject_cast<QQuickItem*>(dialog->property("contentItem").value<QObject*>()) : nullptr;
}

inline QQuickItem* findByType(QObject* dialog, const QString& type, const QString& text = QString())
{
	return findItem(contentItem(dialog), [&](QQuickItem* i) {
		return QString(i->metaObject()->className()).startsWith(type)
				&& (text.isNull() || i->property("text").toString() == text);
	});
}

// returns the column of a trigger in the main window, i.e. "Bass"
inline QVariant triggerColumn(QQmlApplicationEngine& engine, const QString& name)
{
	auto* window = qobject_cast<QQuickWindow*>(engine.rootObjects().value(0));
	return QVariant::fromValue<QObject*>(window ? findItem(window->contentItem(), [&](QQuickItem* i) {
		return QString(i->metaObject()->className()).startsWith("TriggerSettings_") && i->property("triggerName").toString() == name;
	}) : nullptr);
}

// Settings and presets of the installed app are never touched, and the microphone is never opened.
inline void prepareTests(QTemporaryDir& settingsDir)
{
	QCoreApplication::setOrganizationName("Sound2LightTests");
	// each test program has its own preset folder, because they can run at the same time:
	QCoreApplication::setApplicationName(QFileInfo(QCoreApplication::applicationFilePath()).baseName());
	QStandardPaths::setTestModeEnabled(true);
	QSettings::setDefaultFormat(QSettings::IniFormat);
	QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, settingsDir.path());
	QCoreApplication::setLibraryPaths({});  // no audio plugins
}

#define SOUND2LIGHT_TEST_MAIN(TestClass) \
	int main(int argc, char** argv) \
	{ \
		QCoreApplication::setAttribute(Qt::AA_DontUseNativeDialogs); \
		QApplication app(argc, argv); \
		QTemporaryDir settingsDir; \
		prepareTests(settingsDir); \
		TestClass test; \
		return QTest::qExec(&test, argc, argv); \
	}

#endif // TESTAPP_H

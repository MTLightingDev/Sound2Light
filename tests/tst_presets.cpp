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

// Saving, loading and resetting presets, and the "unsaved changes" mark
#include "TestApp.h"

#include <QFileDialog>
#include <QLineEdit>

class TestPresets : public QObject
{
	Q_OBJECT

	std::unique_ptr<TestApp> m_app;
	MainController& c() { return m_app->c; }

	// The prompt of a dialog that asks what to do with unsaved changes
	static QObject* unsavedPrompt(QObject* object)
	{
		if (!object) return nullptr;
		if (object->property("title").toString() == "Unsaved Changes") return object;
		QObjectList children = object->children();
		if (auto* item = qobject_cast<QQuickItem*>(object)) {
			for (QQuickItem* child : item->childItems()) children << child;
		}
		for (QObject* child : children) {
			if (QObject* result = unsavedPrompt(child)) return result;
		}
		return nullptr;
	}

	void makeUnsavedChanges()
	{
		c().resetPreset();
		c().setBPMOscCommands({"/mine=<BPM>"});
		TestAccess::setModified(c(), true);
	}

private slots:
	void init()
	{
		m_app.reset(new TestApp);
		connect(&c(), SIGNAL(presetChanged()), &c(), SLOT(onPresetChanged()));
	}
	void cleanup() { m_app.reset(); }

	// the triggers may be in use, so they must not be reset
	void deleteLoadedPreset()
	{
		QString file = m_app->path("loaded.s2l");
		c().m_bassController->setThreshold(0.77);
		QVERIFY(c().savePresetAs(file));
		QVERIFY(!c().getPresetChangedButNotSaved());
		c().deletePreset(file);
		QVERIFY(!QFile::exists(file));
		QCOMPARE(c().m_bassController->getThreshold(), 0.77);
		QVERIFY(c().getPresetName().isEmpty());
		QVERIFY(c().getPresetChangedButNotSaved());
	}

	void changesAreMarked()
	{
		auto marks = [&](const std::function<void()>& change) {
			TestAccess::setModified(c(), false);
			change();
			return c().getPresetChangedButNotSaved();
		};
		auto* bass = c().m_bassController;
		// each change is done twice, the second time nothing changes:
		std::vector<std::pair<const char*, std::function<void()>>> changes{
			{"BPM targets", [&] { c().setBPMOscCommands({"/a=<BPM>"}); }},
			{"BPM range", [&] { c().setMinBPM(100); }},
			{"auto BPM", [&] { c().setAutoBpm(true); }},
			{"waveform", [&] { c().setWaveformVisible(false); }},
			{"low solo", [&] { c().setLowSoloMode(true); }},
			{"band mute", [&] { bass->setMute(true); }},
		};
		for (auto& change : changes) {
			QVERIFY2(marks(change.second), change.first);
			QVERIFY2(!marks(change.second), change.first);
		}
		QVERIFY(marks([&] { c().toggleBPMMute(); }));
		QVERIFY(marks([&] { bass->toggleMute(); }));
		QVERIFY(marks([&] { bass->setThreshold(0.3); }));

		TestAccess::setModified(c(), true);
		QVERIFY(c().savePresetAs(m_app->path("a.s2l")));
		QVERIFY(!c().getPresetChangedButNotSaved());
		QVERIFY(!marks([&] { c().loadPreset(m_app->path("a.s2l")); }));
		QVERIFY(!marks([&] { c().resetPreset(); }));
	}

	void saveToInvalidFolder()
	{
		QFile file(m_app->path("file"));  // a file can't be used as a folder
		QVERIFY(file.open(QIODevice::WriteOnly));
		file.close();
		TestAccess::setModified(c(), true);
		QVERIFY(!c().savePresetAs(m_app->path("file/x.s2l")));
		QVERIFY(c().getPresetChangedButNotSaved());
	}

	void triggerIsRestored()
	{
		auto* bass = c().m_bassController;
		bass->setMidFreq(123);
		bass->setWidth(0.25);
		bass->setThreshold(0.75);
		bass->setOnDelay(0.1);
		bass->setOffDelay(0.2);
		bass->setMaxHold(0.3);
		bass->setOscMessages("/on=1", "/off=0", "/level=", 0.2, 0.8, "Label");
		QVERIFY(c().savePresetAs(m_app->path("a.s2l")));
		c().resetPreset();
		QVERIFY(bass->getMidFreq() != 123);
		QCOMPARE(bass->getOnMessage(), QString());
		c().loadPreset(m_app->path("a.s2l"));
		QCOMPARE(bass->getMidFreq(), 123);
		QCOMPARE(bass->getWidth(), 0.25);
		QCOMPARE(bass->getThreshold(), 0.75);
		QCOMPARE(bass->getOnDelay(), 0.1);
		QCOMPARE(bass->getOffDelay(), 0.2);
		QCOMPARE(bass->getMaxHold(), 0.3);
		QCOMPARE(bass->getOnMessage(), QString("/on=1"));
		QCOMPARE(bass->getOffMessage(), QString("/off=0"));
		QCOMPARE(bass->getLevelMessage(), QString("/level="));
		QCOMPARE(bass->getMinLevelValue(), 0.2);
		QCOMPARE(bass->getMaxLevelValue(), 0.8);
		QCOMPARE(bass->getLabelText(), QString("Label"));
	}

	// a tempo is only sent when loading a preset if it is known, set by hand and not muted
	void tempoIsRestored()
	{
		c().setBPMOscCommands({"/t/bpm=<BPM>"});
		auto save = [&](const QString& name, float tempo, bool mute, bool automatic) {
			c().setAutoBpm(automatic);
			TestAccess::setTappedBpm(c(), tempo);
			if (c().getBPMMute() != mute) c().toggleBPMMute();
			QVERIFY(c().savePresetAs(m_app->path(name)));
			c().setAutoBpm(false);
			TestAccess::setTappedBpm(c(), 0);
			if (c().getBPMMute()) c().toggleBPMMute();
		};
		save("none.s2l", 0, false, false);
		save("muted.s2l", 120, true, false);
		save("manual.s2l", 120, false, false);
		save("auto.s2l", 120, false, true);
		m_app->sent();
		c().loadPreset(m_app->path("none.s2l"));
		QCOMPARE(m_app->sent(), QStringList());
		c().loadPreset(m_app->path("muted.s2l"));
		QCOMPARE(m_app->sent(), QStringList());
		QVERIFY(c().getBPMMute());
		QCOMPARE(TestAccess::tappedBpm(c()), 120.f);
		c().loadPreset(m_app->path("manual.s2l"));
		QCOMPARE(m_app->sent(), QStringList("/t/bpm=0120"));
		c().loadPreset(m_app->path("auto.s2l"));
		QCOMPARE(m_app->sent(), QStringList());
		QVERIFY(c().getAutoBpm() && TestAccess::bpmTimerIsActive(c()));
	}

	void reset()
	{
		c().setWaveformVisible(true);
		c().setAutoBpm(true);
		c().toggleBPMMute();
		c().m_bassController->setMute(true);
		TestAccess::setTappedBpm(c(), 120);
		QSignalSpy bandMute(c().m_bassController, &TriggerGuiController::muteChanged);
		QSignalSpy bpmMute(&c(), &MainController::bpmMuteChanged);
		c().resetPreset();
		QVERIFY(!c().getAutoBpm());
		QVERIFY(!c().getBPMMute());
		QVERIFY(!c().m_bassController->getMute());
		QCOMPARE(c().getBPM(), 0.f);
		QVERIFY(bandMute.count() > 0);  // the buttons have to follow
		QVERIFY(bpmMute.count() > 0);
		QVERIFY(!c().getPresetChangedButNotSaved());
	}

	// cancelling the file dialog must not throw away the unsaved changes
	void cancelSaving()
	{
		QStringList seen;
		QString fileToSave;
		QTimer timer;
		connect(&timer, &QTimer::timeout, [&] {
			auto* dialog = qobject_cast<QFileDialog*>(QApplication::activeModalWidget());
			if (!dialog) return;
			seen << dialog->windowTitle();
			auto* name = dialog->findChild<QLineEdit*>("fileNameEdit");
			if (fileToSave.isEmpty() || !name) return dialog->reject();
			name->setText(fileToSave);
			QMetaObject::invokeMethod(dialog, "accept");
		});
		timer.start(60);

		QDir presets(c().getPresetDirectory());
		QVERIFY(presets.path().contains("Sound2LightTests"));
		QVERIFY(presets.mkpath("."));
		QVERIFY(c().savePresetAs(presets.filePath("other.s2l")));

		QQmlComponent fileDialog(m_app->engine.get(), QUrl("qrc:/qml/PresetsDialog.qml"));
		QPointer<QObject> first(fileDialog.create());  // deletes itself when it is closed
		QVERIFY2(first, qPrintable(fileDialog.errorString()));
		first->setProperty("visible", true);
		QTest::qWait(100);
		QObject* prompt = unsavedPrompt(contentItem(first));
		QVERIFY(prompt);
		makeUnsavedChanges();
		QMetaObject::invokeMethod(prompt, "accepted");
		QTRY_COMPARE(seen, QStringList("Save Preset As"));
		QTest::qWait(150);
		QCOMPARE(seen, QStringList("Save Preset As"));  // no "Open Preset"

		QQmlComponent listDialog(m_app->engine.get(), QUrl("qrc:/qml/PresetListDialog.qml"));
		QPointer<QObject> second(listDialog.create());
		QVERIFY2(second, qPrintable(listDialog.errorString()));
		second->setProperty("visible", true);
		QTRY_VERIFY(unsavedPrompt(contentItem(second)));
		prompt = unsavedPrompt(contentItem(second));
		prompt->setProperty("presetPath", presets.filePath("other.s2l"));
		makeUnsavedChanges();
		QMetaObject::invokeMethod(prompt, "accepted");
		QCOMPARE(c().getBPMOscCommands(), QStringList("/mine=<BPM>"));
		QVERIFY(c().getPresetChangedButNotSaved());

		makeUnsavedChanges();
		fileToSave = m_app->path("mine.s2l");
		QMetaObject::invokeMethod(prompt, "accepted");
		QTRY_VERIFY(QFile::exists(fileToSave));
		QTRY_COMPARE(c().getPresetName(), QString("other"));
		presets.remove("other.s2l");
		delete first;
		delete second;
	}
};

SOUND2LIGHT_TEST_MAIN(TestPresets)
#include "tst_presets.moc"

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

	// quick changes of the same setting are one step, other changes are separate
	void undoSteps()
	{
		auto* bass = c().m_bassController;
		QVERIFY(!c().getCanUndo() && !c().getCanRedo());
		c().undo();  // does nothing
		for (double value : {0.6, 0.7, 0.8}) bass->setThreshold(value);
		bass->setMidFreq(200);
		c().setLowSoloMode(true);
		QCOMPARE(c().getUndoName(), QString("Lowest band wins"));
		c().undo();
		QVERIFY(!c().getLowSoloMode());
		QCOMPARE(c().getUndoName(), QString("Bass frequency"));
		QCOMPARE(c().getRedoName(), QString("Lowest band wins"));
		c().undo();
		QCOMPARE(bass->getMidFreq(), 80);
		QCOMPARE(bass->getThreshold(), 0.8);
		c().undo();
		QCOMPARE(bass->getThreshold(), 0.5);
		QVERIFY(!c().getCanUndo());
		c().redo();
		c().redo();
		QCOMPARE(bass->getThreshold(), 0.8);
		QCOMPARE(bass->getMidFreq(), 200);
		QVERIFY(c().getCanRedo());
		bass->setWidth(0.3);  // another change
		QVERIFY(!c().getCanRedo());
		QCOMPARE(bass->getMidFreq(), 200);

		// Auto Gain changes the gain all the time, this is not a change by the user:
		c().setAgcEnabled(false);
		c().setFftGain(3);
		QTest::qWait(800);
		c().setAgcEnabled(true);
		TestAccess::gain(c(), 1.7);
		c().setDecibelConversion(true);
		c().undo();
		QCOMPARE(float(c().getFftGain()), 1.7f);
		c().undo();
		QVERIFY(!c().getAgcEnabled());
		QCOMPARE(c().getFftGain(), 3.0);
	}

	// the console type and the waveform are left as they are
	void undoKeepsConsoleType()
	{
		c().m_bassController->setThreshold(0.7);
		c().setConsoleType("Hog 4");
		c().setWaveformVisible(!c().getWaveformVisible());
		const bool waveform = c().getWaveformVisible();
		QCOMPARE(c().getUndoName(), QString("Bass threshold"));
		c().undo();
		QCOMPARE(c().m_bassController->getThreshold(), 0.5);
		QCOMPARE(c().getConsoleType(), QString("Hog 4"));
		QCOMPARE(c().getWaveformVisible(), waveform);
	}

	void undoMute()
	{
		auto* bass = c().m_bassController;
		auto* high = c().m_highController;
		bass->toggleMute();
		bass->toggleMute();  // quickly, but still two steps
		QCOMPARE(c().getUndoName(), QString("Bass mute"));
		c().undo();
		QVERIFY(bass->getMute());
		c().undo();
		QVERIFY(!bass->getMute() && !c().getCanUndo());

		// Mute all is one step, and undo keeps what was muted before:
		high->toggleMute();
		c().setAllMuted(true);
		QVERIFY(bass->getMute() && c().m_silenceController->getMute());
		QCOMPARE(c().getUndoName(), QString("Mute all"));
		c().undo();
		QVERIFY(!bass->getMute() && !c().m_silenceController->getMute() && high->getMute());
		c().redo();
		QVERIFY(bass->getMute() && high->getMute());
		c().setAllMuted(false);
		QCOMPARE(c().getUndoName(), QString("Unmute all"));
		c().undo();
		QVERIFY(bass->getMute() && high->getMute());

		c().toggleBPMMute();
		QCOMPARE(c().getUndoName(), QString("BPM mute"));
		c().undo();
		QVERIFY(!c().getBPMMute());
	}

	// the output is a step, but not a change of the preset
	void undoOutput()
	{
		c().setOscEnabled(false);
		QCOMPARE(c().getUndoName(), QString("Output off"));
		QVERIFY(!c().getPresetChangedButNotSaved());
		c().undo();
		QVERIFY(c().getOscEnabled());
		QCOMPARE(c().getRedoName(), QString("Output off"));
		QVERIFY(!c().getPresetChangedButNotSaved());
		c().redo();
		QVERIFY(!c().getOscEnabled());
		c().setOscEnabled(true);
		QCOMPARE(c().getUndoName(), QString("Output on"));
		c().undo();
		QVERIFY(!c().getOscEnabled());
	}

	// tapping switches Auto BPM off, undo switches it on again
	void undoTapTempo_data()
	{
		QTest::addColumn<bool>("waveform");  // the detection is always running with it
		QTest::newRow("with waveform") << true;
		QTest::newRow("without waveform") << false;
	}
	void undoTapTempo()
	{
		QFETCH(bool, waveform);
		c().setWaveformVisible(waveform);
		c().setBPMOscCommands({"/t/bpm=<BPM>"});
		c().setAutoBpm(true);
		m_app->sent();
		auto tap = [&](int ms) { c().triggerBeat(); QTest::qWait(ms); c().triggerBeat(); QTest::qWait(ms); c().triggerBeat(); };
		tap(800);  // longer than the time that merges other changes
		const float first = TestAccess::tappedBpm(c());
		QVERIFY(first > 60 && !c().getAutoBpm());
		QCOMPARE(c().getUndoName(), QString("tap tempo"));
		m_app->sent();
		c().undo();
		QVERIFY(c().getAutoBpm() && c().getBPMActive());
		QCOMPARE(m_app->sent(), QStringList());  // the detection sends its own
		QCOMPARE(c().getUndoName(), QString("Auto BPM"));
		c().redo();
		QVERIFY(!c().getAutoBpm());
		QCOMPARE(TestAccess::tappedBpm(c()), first);
		QCOMPARE(m_app->sent(), QStringList({"/t/bpm=0" + QString::number(qRound(first))}));

		// a typed tempo is another step, undo brings the tapped one back and sends it:
		c().setBPM(140);
		QCOMPARE(c().getUndoName(), QString("tempo"));
		m_app->sent();
		c().undo();
		QVERIFY(!c().getAutoBpm());
		QCOMPARE(TestAccess::tappedBpm(c()), first);
		QCOMPARE(m_app->sent(), QStringList({"/t/bpm=0" + QString::number(qRound(first))}));

		// ticking Auto BPM is undone to the manual value:
		c().redo();
		c().setAutoBpm(true);
		c().undo();
		QVERIFY(!c().getAutoBpm());
		QCOMPARE(TestAccess::tappedBpm(c()), 140.f);

		// a muted tempo is restored, but not sent:
		c().toggleBPMMute();
		c().setBPM(90);
		m_app->sent();
		c().undo();
		QCOMPARE(TestAccess::tappedBpm(c()), 140.f);
		QCOMPARE(m_app->sent(), QStringList());
	}

	// showing the waveform starts the detection, but a manual tempo stays
	void waveformKeepsManualTempo()
	{
		c().setWaveformVisible(false);
		c().setBPM(140);
		c().setWaveformVisible(true);
		QCOMPARE(TestAccess::tappedBpm(c()), 140.f);
		c().setLiveView(false);
		c().setLiveView(true);
		QCOMPARE(c().getBPM(), 140.f);
		QCOMPARE(c().getUndoName(), QString("tempo"));
	}

	// the name has to follow, otherwise Save would write into the wrong file
	void undoLoading()
	{
		auto* bass = c().m_bassController;
		const QString a = m_app->path("a.s2l"), b = m_app->path("b.s2l");
		c().setBPMOscCommands({"/t/bpm=<BPM>"});
		TestAccess::setTappedBpm(c(), 100);
		bass->setThreshold(0.6);
		bass->setOscMessages("/t/a_on", "/t/a_off", "", 0, 1, "A");
		QVERIFY(c().savePresetAs(a));
		bass->setThreshold(0.7);
		bass->setMute(true);
		TestAccess::setTappedBpm(c(), 120);
		c().setConsoleType("Hog 4");
		bass->setOscMessages("/t/b_on", "/t/b_off", "", 0, 1, "B");
		QVERIFY(c().savePresetAs(b));
		c().loadPreset(a);
		QCOMPARE(bass->getThreshold(), 0.6);
		QCOMPARE(c().getUndoName(), QString("loading a preset"));
		m_app->sent();

		c().undo();
		QCOMPARE(c().getPresetName(), QString("b"));
		QVERIFY(!c().getPresetChangedButNotSaved());
		QCOMPARE(bass->getThreshold(), 0.7);
		QCOMPARE(bass->getOnMessage(), QString("/t/b_on"));
		QVERIFY(bass->getMute());
		QCOMPARE(c().getConsoleType(), QString("Hog 4"));
		QCOMPARE(TestAccess::tappedBpm(c()), 120.f);
		QCOMPARE(m_app->sent(), QStringList());  // no tempo and no message of a trigger

		// what was changed before saving is not what the file contains:
		c().undo();
		QCOMPARE(c().getPresetName(), QString("b"));
		QVERIFY(c().getPresetChangedButNotSaved());
		c().redo();
		QVERIFY(!c().getPresetChangedButNotSaved());
		c().redo();
		QCOMPARE(c().getPresetName(), QString("a"));
		QCOMPARE(bass->getThreshold(), 0.6);
		QVERIFY(!c().getPresetChangedButNotSaved());

		// a deleted file is not used again:
		c().deletePreset(b);
		c().undo();
		QVERIFY(c().getPresetName().isEmpty());
		QVERIFY(c().getPresetChangedButNotSaved());

		c().resetPreset();
		QCOMPARE(bass->getThreshold(), 0.5);
		c().undo();
		QCOMPARE(bass->getThreshold(), 0.7);
		QCOMPARE(bass->getOnMessage(), QString("/t/b_on"));
	}

	// the range moves a tapped tempo, undo moves it back without sending it
	void undoRange()
	{
		c().setBPMOscCommands({"/t/bpm=<BPM>"});
		c().setBPM(80);
		m_app->sent();
		c().setMinBPM(150);
		QCOMPARE(TestAccess::tappedBpm(c()), 160.f);
		m_app->sent();
		c().undo();
		QCOMPARE(c().getMinBPM(), 75);
		QCOMPARE(TestAccess::tappedBpm(c()), 80.f);
		QCOMPARE(m_app->sent(), QStringList());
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
		QVERIFY(QDir().mkpath(c().getPresetDirectory()));
		c().setBPMOscCommands({"/mine=<BPM>"});
		QVERIFY(!c().saveCurrentPreset());
		QCOMPARE(seen, QStringList("Save Preset As"));
		QVERIFY(c().getPresetChangedButNotSaved());
		QCOMPARE(c().getBPMOscCommands(), QStringList("/mine=<BPM>"));

		fileToSave = m_app->path("mine.s2l");
		QVERIFY(c().saveCurrentPreset());
		QVERIFY(QFile::exists(fileToSave));
		QCOMPARE(c().getPresetName(), QString("mine"));
		QVERIFY(!c().getPresetChangedButNotSaved());
	}

	void managePresets()
	{
		QDir dir(c().getPresetDirectory());
		QVERIFY(dir.path().contains("Sound2LightTests"));
		QVERIFY(dir.removeRecursively());
		auto file = [&](const QString& name) { return dir.filePath(name + ".s2l"); };
		auto* bass = c().m_bassController;

		bass->setThreshold(0.6);
		bass->setMidFreq(200);  // so that the next change of the threshold is a step of its own
		QCOMPARE(c().saveNewPreset(" Friday "), QString());  // the folder is created
		QCOMPARE(c().getPresetName(), QString("Friday"));
		QVERIFY(c().isLoadedPreset(file("Friday")));
		bass->setThreshold(0.7);

		// other presets are never replaced, and the name has to work on all systems:
		for (const char* name : {"", "  ", "Friday", "a.b", "a/b", "a\\b", "a:b", "a?", "autosave"}) {
			QVERIFY2(!c().saveNewPreset(name).isEmpty(), name);
		}
		QCOMPARE(dir.entryList(QDir::Files), QStringList("Friday.s2l"));
		QVERIFY(c().getPresetChangedButNotSaved());

		// a copy contains what was saved, and isn't loaded:
		QCOMPARE(c().duplicatePreset(file("Friday")), QString());
		QCOMPARE(c().duplicatePreset(file("Friday")), QString());
		QCOMPARE(dir.entryList(QDir::Files, QDir::Name), QStringList({"Friday copy 2.s2l", "Friday copy.s2l", "Friday.s2l"}));
		QCOMPARE(c().getPresetName(), QString("Friday"));
		QVERIFY(!c().duplicatePreset(file("missing")).isEmpty());

		// renaming the loaded preset keeps the unsaved changes and undo:
		QVERIFY(!c().renamePreset(file("Friday"), "Friday copy").isEmpty());
		QVERIFY(QFile::exists(file("Friday")));
		QCOMPARE(c().renamePreset(file("Friday"), "Friday"), QString());
		QCOMPARE(c().renamePreset(file("Friday"), "friday"), QString());  // only the case
		QVERIFY(dir.entryList(QDir::Files).contains("friday.s2l"));
		QCOMPARE(c().renamePreset(file("friday"), "Late Show"), QString());
		QVERIFY(!QFile::exists(file("friday")));
		QCOMPARE(c().getPresetName(), QString("Late Show"));
		QCOMPARE(bass->getThreshold(), 0.7);
		QVERIFY(c().getPresetChangedButNotSaved());
		c().undo();
		QCOMPARE(c().getPresetName(), QString("Late Show"));
		QVERIFY(!c().getPresetChangedButNotSaved());  // like the file
		c().redo();
		QVERIFY(c().saveCurrentPreset());
		QVERIFY(!QFile::exists(file("friday")));

		// the copy was not changed. Loading replaces unsaved changes, and undo brings them back:
		bass->setThreshold(0.8);
		c().loadPreset(file("Friday copy"));
		QCOMPARE(bass->getThreshold(), 0.6);
		c().undo();
		QCOMPARE(bass->getThreshold(), 0.8);
		QCOMPARE(c().getPresetName(), QString("Late Show"));
		QVERIFY(c().getPresetChangedButNotSaved());

		// renaming another preset doesn't change which one is loaded:
		QCOMPARE(c().renamePreset(file("Friday copy"), "Saturday"), QString());
		QCOMPARE(c().getPresetName(), QString("Late Show"));

		// if the Trash can't be used, the preset stays:
		TestAccess::setTrash(c(), [](const QString&) { return false; });
		QVERIFY(!c().deletePreset(file("Late Show")).isEmpty());
		QVERIFY(QFile::exists(file("Late Show")));
		QCOMPARE(c().getPresetName(), QString("Late Show"));
		QStringList trash;
		TestAccess::setTrash(c(), [&](const QString& name) { trash << name; return QFile::remove(name); });
		QCOMPARE(c().deletePreset(file("Saturday")), QString());
		QCOMPARE(trash, QStringList(file("Saturday")));
		QCOMPARE(c().getPresetName(), QString("Late Show"));
		QVERIFY(dir.removeRecursively());
	}
};

SOUND2LIGHT_TEST_MAIN(TestPresets)
#include "tst_presets.moc"

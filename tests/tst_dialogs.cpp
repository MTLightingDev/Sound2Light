// The main window and all dialogs
#include "TestApp.h"

#include <QFileDialog>
#include <QMessageBox>
#include <QSignalSpy>

// An audio input that can be opened or not
struct FakeInput : AudioInputInterface
{
	bool works = false;
	QStringList opened;  // names passed to setInputByName()

	using AudioInputInterface::AudioInputInterface;
	QStringList getAvailableInputs() const override { return {"Fake"}; }
	QString getDefaultInputName() const override { return "Fake"; }
	QString getActiveInputName() const override { return opened.value(opened.size() - 1); }
	void setInputByName(const QString& name) override { opened << name; }
	bool isOpen() const override { return works && !opened.isEmpty(); }
	qreal getVolume() const override { return 1; }
	void setVolume(const qreal&) override {}
};

class TestDialogs : public QObject
{
	Q_OBJECT

	std::unique_ptr<TestApp> m_app;
	QTimer m_messageTimer;
	QStringList m_messages;  // text of all message boxes, they are closed immediately
	MainController& c() { return m_app->c; }

	QObject* open(const QString& name, const QString& property = QString(), const QVariant& value = QVariant())
	{
		QString url = "qrc:/qml/" + name + ".qml";
		c().openDialog(url, property, value);
		QTest::qWait(100);
		return TestAccess::dialogs(c()).value(url);
	}

	// messages are equal if only the format of the number is different
	static bool isSame(const QString& a, const QString& b)
	{
		if (a == b) return true;
		int i = a.lastIndexOf('='), j = b.lastIndexOf('=');
		if (i < 0 || j < 0 || a.left(i) != b.left(j)) return false;
		bool okA, okB;
		double x = a.mid(i + 1).toDouble(&okA), y = b.mid(j + 1).toDouble(&okB);
		return okA && okB && qAbs(x - y) < 1e-6;
	}

	// opens the dialog with the messages, clicks OK, and returns what is wrong (empty if nothing changed)
	QString roundTrip(QQmlComponent& component, const QString& console, const QString& target,
					  const QString& on, const QString& off, const QString& level, double min = 0, double max = 1)
	{
		auto* bass = c().m_bassController;
		c().setConsoleType(console);
		bass->setOscMessages(on, off, level, min, max, "L");
		std::unique_ptr<QObject> dialog(component.create());
		if (!dialog) return component.errorString();
		dialog->setProperty("triggerController", QVariant::fromValue<QObject*>(bass));
		dialog->setProperty("visible", true);
		QCoreApplication::processEvents();
		QQuickItem* box = findByType(dialog.get(), "DarkComboBox");
		QQuickItem* ok = findByType(dialog.get(), "DarkButton", "OK");
		if (!box || !ok) return "controls not found";
		QString shown = box->property("currentText").toString();
		QMetaObject::invokeMethod(ok, "clicked");
		bool same = isSame(bass->getOnMessage(), on) && isSame(bass->getOffMessage(), off)
				&& isSame(bass->getLevelMessage(), level)
				&& (level.isEmpty() || (qAbs(bass->getMinLevelValue() - min) < 1e-6
										&& qAbs(bass->getMaxLevelValue() - max) < 1e-6));
		if (same && shown == target) return QString();
		return QString("shown as '%1', now: '%2' '%3' '%4'").arg(shown, bass->getOnMessage(),
				bass->getOffMessage(), bass->getLevelMessage());
	}

private slots:
	void initTestCase()
	{
		connect(&m_messageTimer, &QTimer::timeout, this, [this] {
			for (QWidget* widget : QApplication::topLevelWidgets()) {
				auto* box = qobject_cast<QMessageBox*>(widget);
				if (!box || !box->isVisible()) continue;
				m_messages << box->text();
				box->done(0);
			}
		});
		m_messageTimer.start(20);
	}

	void init()
	{
		m_messages.clear();
		m_app.reset(new TestApp);
		connect(&c(), SIGNAL(presetChanged()), &c(), SLOT(onPresetChanged()));
	}
	void cleanup() { m_app.reset(); }

	// This has to be the first test: the message about a missing audio input quits the app, and after that
	// file dialogs return immediately.
	void saveDiagnosticReport()
	{
		c().initBeforeQmlIsLoaded();
		m_app->engine->load(QUrl("qrc:/qml/main.qml"));
		c().setOscIpAddress("10.1.2.3");
		QObject* dialog = open("SettingsDialog");
		QQuickItem* button = findByType(dialog, "DarkButton", "Save Diagnostic Report");
		QVERIFY(button);
		// the layout has a fixed height, so all buttons have to fit:
		QQuickItem* ok = findByType(dialog, "DarkButton", "OK");
		QVERIFY(ok);
		for (bool tcp : {true, false}) {
			c().setUseTcp(tcp);
			QTest::qWait(50);
			QVERIFY(ok->mapToItem(contentItem(dialog), QPointF(0, ok->height())).y() <= contentItem(dialog)->height());
		}

		// the button asks for a file name first:
		bool asked = false;
		QTimer cancel;
		connect(&cancel, &QTimer::timeout, this, [&] {
			for (QWidget* widget : QApplication::topLevelWidgets()) {
				auto* files = qobject_cast<QFileDialog*>(widget);
				if (!files || !files->isVisible()) continue;
				asked = true;
				files->reject();
			}
		});
		cancel.start(20);
		QMetaObject::invokeMethod(button, "clicked");
		QTRY_VERIFY(asked);
		QVERIFY(m_messages.isEmpty());

		const QString fileName = m_app->path("report.txt");
		c().saveDiagnosticReportAs(fileName);
		QVERIFY(m_messages.join(" ").contains("Nothing was sent"));

		QFile file(fileName);
		QVERIFY(file.open(QIODevice::ReadOnly));
		const QString text = QString::fromUtf8(file.readAll());
		QVERIFY(text.contains("Console type: Eos"));
		QVERIFY(text.contains("Protocol: UDP"));
		QVERIFY(!text.contains("10.1.2.3"));
	}

	// Once a name was saved, the app started without audio and without telling the user
	void savedInputCannotBeOpened()
	{
		{
			QSettings settings;
			settings.setValue("formatVersion", SETTINGS_FORMAT_VERSION);
			settings.setValue("inputDeviceName", "Unplugged");
		}
		m_app->engine->load(QUrl("qrc:/qml/main.qml"));
		QSignalSpy quit(m_app->engine.get(), SIGNAL(quit()));
		const QString url = "qrc:/qml/InputNotOpenedDialog.qml";

		// the real input, there are no audio devices in the tests:
		c().initAudioInput();
		QTRY_COMPARE(m_messages, QStringList({"The audio input could not be opened."}));
		QTest::qWait(100);

		// trying again without success shows the message again:
		auto* input = new FakeInput(TestAccess::buffer(c()));
		TestAccess::setAudioInput(c(), input);
		QMetaObject::invokeMethod(TestAccess::dialogs(c()).value(url), "accepted");
		QTRY_COMPARE(m_messages.size(), 2);
		QTest::qWait(100);

		// and with success it doesn't:
		input->works = true;
		QMetaObject::invokeMethod(TestAccess::dialogs(c()).value(url), "accepted");
		QTest::qWait(200);
		QCOMPARE(m_messages.size(), 2);
		QCOMPARE(input->opened, QStringList({"Unplugged", "Unplugged"}));

		// the app can still be used without audio:
		QCOMPARE(quit.count(), 0);
		QSettings().clear();
	}

	void mainWindow()
	{
		c().initBeforeQmlIsLoaded();
		c().setUseTcp(false);
		m_app->engine->load(QUrl("qrc:/qml/main.qml"));
		auto* window = qobject_cast<QQuickWindow*>(m_app->engine->rootObjects().value(0));
		QVERIFY(window);
		// status bar:
		QQuickItem* rx = findItem(window->contentItem(), [](QQuickItem* i) {
			return i->property("text").toString().startsWith("Rx:"); });
		QVERIFY(rx);
		c().setOscUdpRxPort(48012);
		QCOMPARE(rx->property("text").toString(), QString("Rx: 48012"));
		// the Escape key and the checkbox control the same setting:
		QObject* escape = nullptr;
		for (QObject* object : window->findChildren<QObject*>()) {
			if (object->property("text").toString().endsWith("able BPM") && object->property("shortcut").isValid()) escape = object;
		}
		QVERIFY(escape);
		QQuickItem* checkBox = findItem(window->contentItem(), [](QQuickItem* i) {
			return i->property("text").toString() == "Auto BPM" && i->property("checked").isValid(); });
		QVERIFY(checkBox);
		c().setAutoBpm(true);
		for (bool expected : {false, true}) {
			QMetaObject::invokeMethod(escape, "trigger");
			QCOMPARE(c().getAutoBpm(), expected);
			QCOMPARE(checkBox->property("checked").toBool(), expected);
		}
		// trying again to open the audio input must not double the updates:
		for (int i = 0; i < 3; ++i) c().initAudioInput();
		QCOMPARE(TestAccess::updateConnections(c()), QList<int>({1, 1}));
		// there is no audio input in the tests, so the user has to be told:
		QTRY_VERIFY(m_messages.join(" ").contains("input devices"));
		QTest::qWait(100);
	}

	// Loading the window once mirrored all thresholds (0.3 -> 0.7)
	void slidersKeepValues()
	{
		QList<TriggerGuiController*> triggers{c().m_bassController, c().m_loMidController, c().m_hiMidController,
					c().m_highController, c().m_envelopeController, c().m_silenceController};
		for (int i = 0; i < triggers.size(); ++i) triggers[i]->setThreshold(0.1 + i * 0.15);
		c().setFftCompression(1.3);
		m_app->engine->load(QUrl("qrc:/qml/main.qml"));
		auto* window = qobject_cast<QQuickWindow*>(m_app->engine->rootObjects().value(0));
		QVERIFY(window);
		auto check = [&] {
			QTest::qWait(100);
			for (int i = 0; i < triggers.size(); ++i) QCOMPARE(triggers[i]->getThreshold(), 0.1 + i * 0.15);
			QVERIFY(qAbs(c().getFftCompression() - 1.3) < 1e-6);
			QVERIFY(findItem(window->contentItem(), [](QQuickItem* i) {
				return i->property("text").toString() == "1.3\nCompressor"; }));
		};
		check();
		window->resize(1000, 600);
		check();

		// the sliders still work, and follow a changed value:
		QQuickItem* slider = findItem(window->contentItem(), [](QQuickItem* i) {
			return QString(i->metaObject()->className()).startsWith("SliderWithIndicator") && i->property("showIndicator").toBool(); });
		QVERIFY(slider);
		c().m_bassController->setThreshold(0.2);
		QCOMPARE(slider->property("value").toDouble(), 0.2);
		QPoint top = slider->mapToScene(QPointF(slider->width() / 2, 5)).toPoint();
		QTest::mousePress(window, Qt::LeftButton, Qt::NoModifier, top);
		QVERIFY(c().m_bassController->getThreshold() > 0.95);
		QTest::mouseMove(window, top + QPoint(0, 40));
		QTest::mouseMove(window, top + QPoint(0, 80));
		QTest::mouseRelease(window, Qt::LeftButton, Qt::NoModifier, top + QPoint(0, 80));
		QVERIFY(c().m_bassController->getThreshold() < 0.9);
	}

	void openWithoutError_data()
	{
		QTest::addColumn<QString>("name");
		for (const char* name : {"SettingsDialog", "OscLogDialog", "AboutDialog", "PresetsDialog", "PresetListDialog",
				"BPMOscMessageDialog", "OscMessageDialog"}) QTest::newRow(name) << name;
	}

	void openWithoutError()
	{
		QFETCH(QString, name);
		m_app->engine->load(QUrl("qrc:/qml/main.qml"));
		QObject* dialog = name == "OscMessageDialog"
				? open(name, "triggerController", QVariant::fromValue<QObject*>(c().m_bassController)) : open(name);
		QVERIFY2(m_messages.isEmpty(), qPrintable(m_messages.join("|")));
		QVERIFY(dialog);
		QVERIFY(dialog->property("visible").toBool());
	}

	void chooseTarget()
	{
		m_app->engine->load(QUrl("qrc:/qml/main.qml"));
		c().setConsoleType("Eos");
		auto* bass = c().m_bassController;
		QObject* dialog = open("OscMessageDialog", "triggerController", QVariant::fromValue<QObject*>(bass));
		QQuickItem* box = findByType(dialog, "DarkComboBox");
		QVERIFY(box);
		QCOMPARE(box->property("currentText").toString(), QString("--- Inactive"));
		box->setProperty("currentIndex", 2);
		QTRY_COMPARE(box->property("currentText").toString(), QString("Macro"));
		QMetaObject::invokeMethod(findByType(dialog, "DarkButton", "OK"), "clicked");
		QTRY_VERIFY(bass->getOnMessage().contains("macro/fire="));
	}

	void addBpmTargets_data()
	{
		QTest::addColumn<QString>("console");
		for (const char* name : {"Eos", "Cobalt 7.3+", "Cobalt 7.2"}) QTest::newRow(name) << name;
	}

	void addBpmTargets()
	{
		QFETCH(QString, console);
		m_app->engine->load(QUrl("qrc:/qml/main.qml"));
		c().setConsoleType(console);
		c().setBPMOscCommands({});
		QObject* dialog = open("BPMOscMessageDialog");
		QQuickItem* add = findByType(dialog, "DarkButton", "Add");
		QQuickItem* ok = findByType(dialog, "DarkButton", "OK");
		QVERIFY(add && ok);
		// this button reacts to being pressed, so a real mouse click is required:
		contentItem(dialog)->setSize(QSizeF(380, 600));
		add->window()->resize(380, 600);
		QTest::qWait(100);
		for (int i = 0; i < 2; ++i) {
			QPoint center = add->mapToScene(QPointF(add->width() / 2, add->height() / 2)).toPoint();
			QTest::mouseClick(add->window(), Qt::LeftButton, Qt::NoModifier, center);
			QTest::qWait(50);
		}
		QMetaObject::invokeMethod(ok, "clicked");
		QTRY_COMPARE(c().getBPMOscCommands().size(), 2);
		m_app->sent();
		c().setBPM(120);
		QStringList messages = m_app->sent(console == "Eos" ? "/eos/" : "/effects/");
		QCOMPARE(messages.size(), 2);
		QVERIFY2(messages[0].contains("120"), qPrintable(messages[0]));
	}

	// the OSC dialog must show existing messages correctly, and must not change them when clicking OK
	void messagesAreKept()
	{
		QQmlComponent component(m_app->engine.get(), QUrl("qrc:/qml/OscMessageDialog.qml"));
		const QString user = "/eos/user/<USER>/", eos = "Eos", cobalt = "Cobalt 7.3+", hog = "Hog 4";
		struct Case { QString console, target, on, off, level; double min = 0, max = 1; };
		QVector<Case> cases{
			{eos, "Channel", user + "chan/7=80", user + "chan/7=5", ""},
			{eos, "Channel", "", "", user + "chan/7=", 0, 100},
			{eos, "Group", "", "", user + "group/2.5=", 0, 100},
			{eos, "Macro", user + "macro/fire=3", "", ""},
			{eos, "Macro", "", user + "macro/fire=4", ""},
			{eos, "Submaster", "", "", user + "sub/3="},
			{eos, "Bump Sub", user + "sub/3/fire=1.0", user + "sub/3/fire=0.0", ""},
			{eos, "Cue", user + "cue/2/1.5/fire", user + "cue/2/3/fire", ""},
			{eos, "Fader", user + "fader/2/3=1", user + "fader/2/3=0", ""},
			{eos, "Custom", "/eos/key/go_0", "", ""},
			{eos, "Custom", "", "/my/off=1", ""},
			{eos, "Custom", "", "", "/my/level=", 0.2, 0.8},
			{eos, "Custom", "/eos/cue/5", "", ""},
			{eos, "Custom", user + "macro/fire=3", "/other=1", ""},
			{eos, "Custom", "", "", user + "sub/3=", 0.2, 0.8},
			{eos, "Custom", user + "chan/7=80", user + "chan/8=5", ""},
			{eos, "Custom", "/eos/chan/5=50", "/eos/chan/5=0", ""},
			{cobalt, "Master", "", "", "/cobalt/playback/3/level="},
			{cobalt, "Direct Select", "/cobalt/directselect=1,2,3", "", ""},
			{cobalt, "GOTO", "/cobalt/playback/goto/2.5", "/cobalt/playback/goto/1", ""},
			{cobalt, "BeatBoss Tap", "/cobalt/beatboss/2/tap", "", ""},
			{"Cobalt 7.2", "Master", "", "", "/masters/fader/3="},
			{"ColorSource", "Playback", "", "", "/cs/playback/3/level="},
			{"ColorSource", "Playback Bump", "/cs/playback/3/fire=1", "/cs/playback/3/fire=0", ""},
			{hog, "Fader", "/hog/hardware/fader/3=255", "/hog/hardware/fader/3=0", ""},
			{hog, "Fader", "", "", "/hog/hardware/fader/3=", 0, 255},
		};
		for (QString group : {"2", "2.5", "1.001", "12.345", "9999.999"}) {
			cases.append({eos, "Group", user + "group/" + group + "=100", user + "group/" + group + "=0", ""});
		}
		int type = 0;
		for (QString target : {"Cue List", "Scene", "Macro"}) {
			QString item = QString::number(type++) + ",4";
			cases.append({hog, target, "/hog/playback/go=" + item, "", ""});
			cases.append({hog, target, "/hog/playback/go=" + item, "/hog/playback/release=" + item, ""});
		}
		for (QString console : {"Eos", "Cobalt 7.3+", "Cobalt 7.2", "ColorSource", "Hog 4"}) {
			cases.append({console, "--- Inactive", "", "", ""});
			cases.append({console, "Custom", "/my/on=1", "/my/off=text", ""});
			cases.append({console, "Custom", "/my/on", "", "/my/level=", 0.25, 0.75});
		}
		// percent values must not change by rounding:
		for (int i = 0; i <= 100; i += 7) {
			auto value = [](int percent) { return QString::number(percent / 100.0); };
			QString on = value(i), off = value(100 - i);
			cases.append({eos, "Submaster", user + "sub/3=" + on, user + "sub/3=" + off, ""});
			cases.append({cobalt, "Master", "/cobalt/playback/3/level=" + on, "/cobalt/playback/3/level=" + off, ""});
			cases.append({"ColorSource", "Playback", "/cs/playback/3/level=" + on, "/cs/playback/3/level=" + off, ""});
		}
		QStringList problems;
		for (const Case& t : cases) {
			QString problem = roundTrip(component, t.console, t.target, t.on, t.off, t.level, t.min, t.max);
			if (!problem.isEmpty()) problems << QString("%1 %2 '%3' '%4' '%5': %6").arg(t.console, t.target, t.on, t.off, t.level, problem);
		}
		QVERIFY2(problems.isEmpty(), qPrintable(problems.join("\n")));
	}
};

SOUND2LIGHT_TEST_MAIN(TestDialogs)
#include "tst_dialogs.moc"

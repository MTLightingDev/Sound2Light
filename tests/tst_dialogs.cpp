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

// The main window and all dialogs
#include "TestApp.h"

#include <QQmlExpression>
#include <QScreen>
#include "PlotItem.h"

#include <eossynckit/discovery.h>

#include <QAbstractButton>
#include <QDesktopServices>
#include <QFileDialog>
#include <QMessageBox>
#include <QSignalSpy>
#include <QTcpServer>
#include <QTcpSocket>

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
	QMessageBox::StandardButton m_answer = QMessageBox::NoButton;  // clicked in message boxes, if they have it
	QStringList m_urls;  // addresses that would have been opened in the web browser
	MainController& c() { return m_app->c; }

	QObject* open(const QString& name, const QString& property = QString(), const QVariant& value = QVariant())
	{
		QString url = "qrc:/qml/" + name + ".qml";
		c().openDialog(url, property, value);
		QTest::qWait(100);
		return TestAccess::dialogs(c()).value(url);
	}

	QQuickWindow* openMainWindow()
	{
		c().initBeforeQmlIsLoaded();
		m_app->engine->load(QUrl("qrc:/qml/main.qml"));
		auto* window = qobject_cast<QQuickWindow*>(m_app->engine->rootObjects().value(0));
		if (window) {
			// Windows limits a window to the size of the screen (1024 x 768 on GitHub) unless it has its own limit:
			window->setMaximumSize(QSize(4000, 4000));
			window->resize(1200, 800);
		}
		QTest::qWait(100);
		return window;
	}

	// never search the real network in a test, and contact no real console
	void noConsoles()
	{
		TestAccess::consoleFinder(c()).setSearch([](int, std::string&) { return std::vector<eossynckit::FoundConsole>(); });
		TestAccess::connectionCheck(c()).setPorts({}, {}, {});
	}

	static QQuickItem* named(QQuickWindow* window, const QString& objectName)
	{
		QQuickItem* item = findItem(window->contentItem(), [&](QQuickItem* i) { return i->objectName() == objectName; });
		if (!item) qFatal("%s is missing", qPrintable(objectName));
		return item;
	}

	static QPoint centre(QQuickItem* item) { return item->mapToScene(QPointF(item->width() / 2, item->height() / 2)).toPoint(); }

	static void click(QQuickWindow* window, QQuickItem* item)
	{
		QTest::mouseClick(window, Qt::LeftButton, Qt::NoModifier, centre(item));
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

	// opens the window with the messages, applies them, and returns what is wrong (empty if nothing changed)
	QString roundTrip(QQmlComponent& component, const QString& console, const QString& target,
					  const QString& on, const QString& off, const QString& level, double min = 0, double max = 1)
	{
		auto* bass = c().m_bassController;
		c().setConsoleType(console);
		bass->setOscMessages(on, off, level, min, max, "L");
		std::unique_ptr<QObject> dialog(component.create());
		if (!dialog) return component.errorString();
		dialog->setProperty("trigger", triggerColumn(*m_app->engine, "Bass"));
		QMetaObject::invokeMethod(dialog.get(), "open");
		QCoreApplication::processEvents();
		QQuickItem* box = findByType(dialog.get(), "DarkComboBox");
		if (!box) return "controls not found";
		if (dialog->property("changed").toBool()) return "shown as changed";
		QString shown = box->property("currentText").toString();
		QMetaObject::invokeMethod(dialog.get(), "store");  // Apply does nothing without a change
		bool same = isSame(bass->getOnMessage(), on) && isSame(bass->getOffMessage(), off)
				&& isSame(bass->getLevelMessage(), level)
				&& (level.isEmpty() || (qAbs(bass->getMinLevelValue() - min) < 1e-6
										&& qAbs(bass->getMaxLevelValue() - max) < 1e-6));
		if (same && shown == target) return QString();
		return QString("shown as '%1', now: '%2' '%3' '%4'").arg(shown, bass->getOnMessage(),
				bass->getOffMessage(), bass->getLevelMessage());
	}

	// returns the menu item with this text (without the "&" of the shortcut key)
	static QObject* menuItem(QQuickWindow* window, const QString& text)
	{
		QObject* bar = window->property("menuBar").value<QObject*>();
		if (!bar) return nullptr;
		for (QObject* object : bar->findChildren<QObject*>()) {
			if (object->property("shortcut").isValid() && object->property("text").toString().remove('&') == text) return object;
		}
		return nullptr;
	}

private slots:
	void openUrl(const QUrl& url) { m_urls << url.toString(); }

	void initTestCase()
	{
		connect(&m_messageTimer, &QTimer::timeout, this, [this] {
			for (QWidget* widget : QApplication::topLevelWidgets()) {
				auto* box = qobject_cast<QMessageBox*>(widget);
				if (!box || !box->isVisible()) continue;
				m_messages << box->text();
				if (box->button(m_answer)) box->button(m_answer)->click();
				else box->done(0);
			}
		});
		m_messageTimer.start(20);
	}

	void init()
	{
		m_messages.clear();
		m_answer = QMessageBox::NoButton;
		m_app.reset(new TestApp);
		// if something quits the app, all later dialogs would close immediately:
		m_app->engine->disconnect(qApp);
		connect(&c(), SIGNAL(presetChanged()), &c(), SLOT(onPresetChanged()));
	}
	void cleanup() { m_app.reset(); }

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
		QQuickItem* content = contentItem(dialog);
		QQuickItem* graphics = findItem(content, [](QQuickItem* i) { return i->objectName() == "graphicsRow"; });
		QVERIFY(graphics);
		for (bool windows : {true, false}) {
			graphics->setVisible(windows);
			content->window()->resize(QSize(380, int(content->implicitHeight())));  // the window has no size without a screen
			content->setSize(QSizeF(380, content->implicitHeight()));
			QTest::qWait(50);
			const double bottom = ok->mapToItem(content, QPointF(0, ok->height())).y();
			QVERIFY2(bottom <= content->height() - 10, qPrintable(QString::number(bottom)));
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
	// the first start opens the steps, and nothing else on top of them
	void firstStart()
	{
		const QString url = "qrc:/qml/GetStartedDialog.qml";
		QSettings().clear();
		noConsoles();
		QVERIFY(openMainWindow());
		c().initAudioInput();  // there is no device in the tests
		auto* input = new FakeInput(TestAccess::buffer(c()));  // can't be opened
		TestAccess::setAudioInput(c(), input);
		c().initAfterQmlIsLoaded();
		QTest::qWait(100);
		QObject* dialog = TestAccess::dialogs(c()).value(url);
		QVERIFY(dialog && dialog->property("visible").toBool());
		QCOMPARE(TestAccess::dialogs(c()).size(), 1);
		QVERIFY2(m_messages.isEmpty(), qPrintable(m_messages.join("|")));
		QVERIFY(!TestAccess::consoleFinder(c()).isSearching());  // the network is only searched on request

		// the next start has settings and doesn't open it:
		c().savePresetIndependentSettings();
		m_app.reset(new TestApp);
		noConsoles();
		QVERIFY(openMainWindow());
		input = new FakeInput(TestAccess::buffer(c()));
		input->works = true;
		TestAccess::setAudioInput(c(), input);
		c().initAfterQmlIsLoaded();
		QTest::qWait(100);
		QVERIFY(TestAccess::dialogs(c()).isEmpty());
		QSettings().clear();
	}

	void getStarted()
	{
		QQuickWindow* window = openMainWindow();
		QVERIFY(window);
		noConsoles();
		auto* input = new FakeInput(TestAccess::buffer(c()));
		input->works = true;
		TestAccess::setAudioInput(c(), input);
		QMetaObject::invokeMethod(menuItem(window, "Get Started..."), "trigger");
		QPointer<QObject> dialog = TestAccess::dialogs(c()).value("qrc:/qml/GetStartedDialog.qml");
		QVERIFY(dialog && dialog->property("visible").toBool());
		auto item = [&](const QString& name) {
			return findItem(contentItem(dialog), [&](QQuickItem* i) { return i->objectName() == name; }); };
		auto done = [&](const char* step) { return item(step)->property("done").toBool(); };
		auto status = [&](const char* step) { return item(step)->property("status").toString(); };
		QCOMPARE(item("setupClose")->property("text").toString(), QString("Finish Later"));
		QQuickItem* content = contentItem(dialog);
		content->window()->resize(int(content->implicitWidth()), int(content->implicitHeight()));  // it has no size without a screen
		content->setSize(QSizeF(content->implicitWidth(), content->implicitHeight()));

		// 1. silence and the noise of an open input are not enough:
		QVERIFY(status("soundStep").startsWith("Choose an audio input"));
		QMetaObject::invokeMethod(item("setupInput"), "activated", Q_ARG(int, 0));
		QCOMPARE(input->opened, QStringList{"Fake"});
		QVERIFY(status("soundStep").startsWith("No sound yet"));
		auto play = [&](double level) {
			QVector<qreal> samples(4000);
			for (int i = 0; i < samples.size(); ++i) samples[i] = level * std::sin(i * 0.05);
			TestAccess::buffer(c())->putSamples(samples, 1);
			QTest::qWait(150);
		};
		play(0.002);
		QVERIFY(!done("soundStep"));
		play(0.2);
		QVERIFY(done("soundStep"));
		QCOMPARE(c().getInputLevel(), 0.0);  // nothing new
		// another input has to prove itself again:
		c().setInputByName("Other");
		QVERIFY(!done("soundStep"));
		play(0.2);
		QVERIFY(done("soundStep"));
		input->works = false;
		c().setInputByName("Broken");
		QVERIFY(status("soundStep").contains("could not be opened"));
		input->works = true;
		c().setInputByName("Fake");
		play(0.2);

		// 2. UDP can't tell if there is a console:
		QVERIFY(!done("consoleStep"));
		QVERIFY(status("consoleStep").contains("not confirmed"));
		item("setupAddress")->setProperty("text", "10.1");
		QVERIFY(!item("setupConnect")->isEnabled());
		item("setupAddress")->setProperty("text", "127.0.0.2");
		QVERIFY(item("setupConnect")->isEnabled());
		QCOMPARE(c().getOscIpAddress(), QString("127.0.0.1"));  // not before the click
		QMetaObject::invokeMethod(item("setupConnect"), "clicked");
		QCOMPARE(c().getOscIpAddress(), QString("127.0.0.2"));
		QTRY_VERIFY(status("consoleStep").startsWith("No answer"));
		QVERIFY(!done("consoleStep"));
		// TCP can, and it notices when the console goes away:
		c().setOscIpAddress("127.0.0.1");
		{
			QTcpServer server;
			QVERIFY(server.listen(QHostAddress::LocalHost));
			c().setOscTcpPort(server.serverPort());
			c().setUseTcp(true);
			QTRY_VERIFY(done("consoleStep"));
			QCOMPARE(status("consoleStep"), QString("Connected to Eos at 127.0.0.1."));
			QVERIFY(item("setupTest")->isEnabled());

			// 3. the test only sends while the button is held, and doesn't change the trigger:
			c().setPropertyWithoutChangingBindings(QVariant::fromValue(item("setupNumber")), "value", 7);
			m_app->sent();
			auto press = [&](bool down) {
				QQuickItem* button = item("setupTest");
				const QPoint pos = button->mapToScene(QPointF(button->width() / 2, button->height() / 2)).toPoint();
				down ? QTest::mousePress(button->window(), Qt::LeftButton, {}, pos) : QTest::mouseRelease(button->window(), Qt::LeftButton, {}, pos);
			};
			press(true);
			QCOMPARE(m_app->sent("/eos/"), QStringList{"/eos/user/0/chan/7=100"});
			press(false);
			QCOMPARE(m_app->sent("/eos/"), QStringList{"/eos/user/0/chan/7=0"});
			QCOMPARE(c().m_bassController->getOnMessage(), QString());
			QVERIFY(!done("lightStep"));

			QMetaObject::invokeMethod(item("setupAssign"), "clicked");
			QCOMPARE(c().m_bassController->getOnMessage(), QString("/eos/user/<USER>/chan/7=100"));
			QCOMPARE(c().m_bassController->getOffMessage(), QString("/eos/user/<USER>/chan/7=0"));
			QCOMPARE(c().m_bassController->getLabelText(), QString("Channel 7"));
			QVERIFY(done("lightStep"));
			QCOMPARE(status("lightStep"), QString("Bass switches Channel 7 in time with the music."));
			QCOMPARE(item("setupClose")->property("text").toString(), QString("Done"));
			c().setOscEnabled(false);
			QVERIFY(status("lightStep").startsWith("The output is off"));
			c().setOscEnabled(true);
			// the message window recognizes the target, and it can be undone:
			QObject* messages = open("OscMessageDialog", "trigger", triggerColumn(*m_app->engine, "Bass"));
			QVERIFY(messages);
			QCOMPARE(findByType(messages, "DarkComboBox")->property("currentText").toString(), QString("Channel"));
			QMetaObject::invokeMethod(messages, "finish");
			for (int i = 0; i < 3; ++i) c().undo();  // output on, output off, the target
			QCOMPARE(c().m_bassController->getOnMessage(), QString());
			QVERIFY(!done("lightStep"));

			// a submaster uses other values:
			item("setupTarget")->setProperty("currentIndex", 1);
			QMetaObject::invokeMethod(item("setupAssign"), "clicked");
			QCOMPARE(c().m_bassController->getOnMessage(), QString("/eos/user/<USER>/sub/7=1"));

			// a test that is still held is released when the window closes:
			m_app->sent();
			press(true);
			QMetaObject::invokeMethod(item("setupClose"), "clicked");
			QCOMPARE(m_app->sent("/eos/"), QStringList({"/eos/user/0/sub/7=1", "/eos/user/0/sub/7=0"}));
			QTRY_VERIFY(!dialog);
		}

		// other brands use their own forms:
		c().setConsoleType("Hog 4");
		dialog = open("GetStartedDialog");
		QVERIFY(dialog && !item("setupTest")->isVisible());
		c().m_bassController->setOscMessages("", "", "", 0, 1, "");
		QVERIFY(status("lightStep").contains("Not assigned"));
		QTRY_VERIFY(!done("consoleStep"));  // the server is gone
	}

	// somebody without an audio device can still use the app, i.e. with the test music
	void noInputDevice()
	{
		QSettings().setValue("formatVersion", SETTINGS_FORMAT_VERSION);  // not the first start
		m_app->engine->load(QUrl("qrc:/qml/main.qml"));
		QSignalSpy quit(m_app->engine.get(), SIGNAL(quit()));
		m_answer = QMessageBox::No;
		c().initAudioInput();
		QTRY_COMPARE(m_messages.size(), 1);
		QTest::qWait(100);
		QCOMPARE(c().getActiveInputName(), QString());

		// trying again without success asks again:
		m_answer = QMessageBox::Retry;
		c().initAudioInput();
		QTRY_VERIFY(m_messages.size() >= 3);

		m_answer = QMessageBox::Yes;
		QTRY_COMPARE(c().getActiveInputName(), QString("Test: Music 128 BPM"));
		QVERIFY(c().isInputOpen());
		QTest::qWait(100);
		QVERIFY(c().getInputLevel() > 0);
		QCOMPARE(quit.count(), 0);
		QSettings().clear();
	}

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
		QSettings().setValue("formatVersion", SETTINGS_FORMAT_VERSION);  // not the first start
		c().initBeforeQmlIsLoaded();
		c().setUseTcp(false);
		m_app->engine->load(QUrl("qrc:/qml/main.qml"));
		auto* window = qobject_cast<QQuickWindow*>(m_app->engine->rootObjects().value(0));
		QVERIFY(window);
		// the top bar shows the ports:
		c().setOscUdpRxPort(48012);
		QVERIFY(named(window, "consoleButton")->property("details").toString().endsWith("Rx 48012"));
		// the shortcut and the checkbox control the same setting:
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
		QSettings().clear();
	}

	void monitor()
	{
		auto* log = qobject_cast<MessageLog*>(m_app->engine->rootContext()->contextProperty("messageLog").value<QObject*>());
		QVERIFY(log);
		QObject* dialog = open("OscLogDialog");
		QVERIFY(dialog);
		QQuickWindow* window = contentItem(dialog)->window();
		window->resize(700, 500);  // the window has no size without a screen
		contentItem(dialog)->setSize(QSizeF(700, 500));
		QVERIFY(log->isActive());
		log->clear();
		QVERIFY(named(window, "monitorEmpty")->isVisible());
		QQuickItem* pause = named(window, "monitorPause");
		QQuickItem* list = named(window, "monitorList");

		// it follows new messages:
		for (int i = 0; i < 100; ++i) log->addIncoming(QString("/s2l/test=%1").arg(i));
		QTRY_COMPARE(log->getCount(), 100);
		QTest::qWait(50);
		QVERIFY(list->property("atYEnd").toBool());
		log->addIncoming("/s2l/test=100");
		QTRY_COMPARE(log->getCount(), 101);
		QTest::qWait(50);
		QVERIFY(list->property("atYEnd").toBool());

		// but not while older ones are read:
		const qreal shown = list->property("contentY").toReal() - 300;
		list->setProperty("contentY", shown);
		QTest::qWait(50);
		auto oldest = [&] {
			QQmlExpression expression(qmlContext(list), list, "indexAt(10, contentY + 50)");
			const int index = expression.evaluate().toInt();
			return log->data(log->index(index), MessageLog::TextRole).toString();
		};
		const QString before = oldest();
		QVERIFY(before.startsWith("/s2l/test="));
		log->addIncoming("/s2l/new");
		QTRY_COMPARE(log->getCount(), 102);
		QTest::qWait(50);
		QCOMPARE(oldest(), before);

		click(window, pause);
		QVERIFY(log->isPaused());
		log->addIncoming("/s2l/later");
		QTRY_COMPARE(pause->property("text").toString(), QString("Resume (1 new)"));
		QCOMPARE(log->getCount(), 102);

		named(window, "monitorSearch")->setProperty("text", "TEST=10");
		QCOMPARE(log->getCount(), 2);  // 10 and 100
		QCOMPARE(log->getWaiting(), 0);
		named(window, "monitorSearch")->setProperty("text", "nothing");
		QVERIFY(named(window, "monitorEmpty")->property("text").toString().contains("filter"));
		QVERIFY(named(window, "monitorEmpty")->isVisible());
		named(window, "monitorSearch")->setProperty("text", "");
		QCOMPARE(log->getWaiting(), 1);
		click(window, pause);
		QCOMPARE(log->getCount(), 103);

		QCOMPARE(named(window, "monitorSource")->property("count").toInt(), MessageLog::getSources().size() + 1);
		c().saveOscLogAs(m_app->path("messages.txt"), log->getText());
		QFile file(m_app->path("messages.txt"));
		QVERIFY(file.open(QIODevice::ReadOnly | QIODevice::Text));
		QCOMPARE(QString::fromUtf8(file.readAll()), log->getText() + "\n");
		c().saveOscLogAs(m_app->path("missing/messages.txt"), "");
		QVERIFY(m_messages.join(" ").contains("could not be saved"));

		// closing it ends the pause, so that nobody is surprised by an old list:
		log->setPaused(true);
		QMetaObject::invokeMethod(dialog, "close");
		QTRY_VERIFY(!log->isActive());
		QVERIFY(!log->isPaused());
	}

	void topBar()
	{
		QQuickWindow* window = openMainWindow();
		QVERIFY(window);
		noConsoles();
		auto text = [&](const QString& name) { return named(window, name)->property("text").toString(); };

		// the preset, and Save only if there is something to save:
		QVERIFY(c().savePresetAs(m_app->path("Friday.s2l")));
		QCOMPARE(text("presetButton"), QString("Friday"));
		QVERIFY(!named(window, "saveButton")->isVisible());
		c().m_bassController->setThreshold(0.33);
		QCOMPARE(text("presetButton"), QString("Friday (edited)"));
		QTRY_VERIFY(named(window, "saveButton")->width() > 0);
		click(window, named(window, "saveButton"));
		QCOMPARE(text("presetButton"), QString("Friday"));
		QVERIFY(!named(window, "saveButton")->isVisible());

		// UDP can't tell if the console is listening, TCP can:
		QCOMPARE(text("consoleButton"), QString("Eos: UDP, not confirmed"));
		c().setOscTcpPort(48003);  // nothing listens there
		c().setUseTcp(true);
		QStringList states;
		auto connection = connect(&c(), &MainController::isConnectedChanged, [&] { states << text("consoleButton"); });
		QTRY_VERIFY(!states.isEmpty());  // it was tried, Windows needs two seconds to refuse a connection
		QTest::qWait(200);
		disconnect(connection);
		states.removeAll("Eos not connected");
		QCOMPARE(states, QStringList());

		QTcpServer console;
		QVERIFY(console.listen(QHostAddress(QHostAddress::LocalHost)));
		c().setOscTcpPort(console.serverPort());
		QTRY_COMPARE(text("consoleButton"), QString("Eos connected"));
		QTRY_VERIFY(console.hasPendingConnections());
		console.close();
		delete console.nextPendingConnection();  // the console is switched off
		QTRY_COMPARE_WITH_TIMEOUT(text("consoleButton"), QString("Eos not connected"), 1000);
		c().setUseTcp(false);
		QTRY_COMPARE(text("consoleButton"), QString("Eos: UDP, not confirmed"));
		c().setConsoleType("Cobalt");
		QCOMPARE(text("consoleButton"), QString("Cobalt 7.2: UDP, not confirmed"));

		// the output button and the setting follow each other:
		QCOMPARE(text("outputButton"), QString("Output on"));
		click(window, named(window, "outputButton"));
		QVERIFY(!c().getOscEnabled());
		QCOMPARE(text("outputButton"), QString("Output off"));
		c().setOscEnabled(true);
		QCOMPARE(text("outputButton"), QString("Output on"));

		const QMap<QString, QString> dialogs{{"presetButton", "PresetsDialog"}, {"inputButton", "AudioInputDialog"},
				{"consoleButton", "ConsoleDialog"}, {"monitorButton", "OscLogDialog"}};
		for (const QString& button : dialogs.keys()) {
			click(window, named(window, button));
			const QString url = "qrc:/qml/" + dialogs[button] + ".qml";
			QTRY_VERIFY2(TestAccess::dialogs(c()).contains(url), qPrintable(button));
			delete TestAccess::dialogs(c()).take(url);
		}
	}

	// everything about presets is done in one window that stays open
	void presetsWindow()
	{
		QDir dir(c().getPresetDirectory());
		QVERIFY(dir.path().contains("Sound2LightTests"));
		QVERIFY(dir.removeRecursively() && dir.mkpath("."));
		auto* bass = c().m_bassController;
		QQuickWindow* window = openMainWindow();
		QVERIFY(window);
		click(window, named(window, "presetButton"));
		const QString url = "qrc:/qml/PresetsDialog.qml";
		QTRY_VERIFY(TestAccess::dialogs(c()).contains(url));
		QPointer<QQuickWindow> dialog = qobject_cast<QQuickWindow*>(TestAccess::dialogs(c()).value(url));
		QVERIFY(dialog);
		dialog->requestActivate();
		QVERIFY(QTest::qWaitForWindowActive(dialog));
		auto item = [&](const QString& name) { return findItem(dialog->contentItem(), [&](QQuickItem* i) { return i->objectName() == name; }); };
		auto button = [&](QQuickItem* parent, const QString& text) {
			return parent ? findItem(parent, [&](QQuickItem* i) {
				return QString(i->metaObject()->className()).startsWith("DarkButton") && i->isVisible() && i->property("text").toString() == text; }) : nullptr;
		};
		auto press = [&](const QString& text, const QString& row = QString()) {
			QQuickItem* found = button(row.isNull() ? dialog->contentItem() : item(row), text);
			if (!found) qFatal("button %s not found", qPrintable(text));
			click(dialog, found);
		};
		auto type = [&](const char* text) { for (const char* ch = text; *ch; ++ch) QTest::keyClick(dialog, *ch); };
		auto task = [&] { return dialog->property("task").toString(); };
		auto error = [&] { return dialog->property("error").toString(); };

		// without a preset, Save asks for the name:
		bass->setThreshold(0.6);
		press("Save");
		QCOMPARE(task(), QString("saveAs"));
		QVERIFY(item("nameField")->hasActiveFocus());
		press("Save");
		QCOMPARE(error(), QString("Enter a name"));
		type("One");
		QCOMPARE(error(), QString());
		QTest::keyClick(dialog, Qt::Key_Return);
		QCOMPARE(task(), QString());
		QCOMPARE(c().getPresetName(), QString("One"));
		QTRY_VERIFY(button(item("preset One"), "One"));
		QTRY_VERIFY(button(item("preset One"), "One")->property("highlighted").toBool());

		bass->setThreshold(0.7);
		press("Save as...");
		type("Two");  // replaces the suggested name
		press("Save");
		QCOMPARE(c().getPresetName(), QString("Two"));
		QTRY_VERIFY(button(item("preset Two"), "Two"));

		// one click loads, even with unsaved changes, and the window stays open:
		bass->setThreshold(0.8);
		press("One", "preset One");
		QCOMPARE(bass->getThreshold(), 0.6);
		QCOMPARE(c().getPresetName(), QString("One"));
		QVERIFY(button(item("preset One"), "One")->property("highlighted").toBool());
		QVERIFY(!button(item("preset Two"), "Two")->property("highlighted").toBool());
		QVERIFY(dialog && dialog->isVisible());
		c().undo();
		QCOMPARE(bass->getThreshold(), 0.8);
		QVERIFY(button(item("preset Two"), "Two")->property("highlighted").toBool());

		// a used name is refused, and the list can't be clicked meanwhile:
		press("Rename", "preset Two");
		QCOMPARE(item("nameField")->property("text").toString(), QString("Two"));
		type("One");
		click(dialog, item("confirmButton"));
		QCOMPARE(error(), QString("This name is already used"));
		click(dialog, button(item("preset One"), "One"));
		QCOMPARE(c().getPresetName(), QString("Two"));
		QTest::keyClick(dialog, Qt::Key_Escape);  // closes only the question
		QCOMPARE(task(), QString());
		QVERIFY(dialog && dialog->isVisible());
		press("Rename", "preset Two");
		type("Three");
		QTest::keyClick(dialog, Qt::Key_Return);
		QCOMPARE(c().getPresetName(), QString("Three"));
		QTRY_VERIFY(button(item("preset Three"), "Three"));
		QTRY_VERIFY(!item("preset Two"));

		press("Duplicate", "preset One");
		QTRY_VERIFY(button(item("preset One copy"), "One copy"));

		// deleting asks:
		press("", "preset Three");
		QCOMPARE(task(), QString("delete"));
		QVERIFY(item("taskText")->property("text").toString().contains("stay as they are"));
		press("Cancel");
		QVERIFY(dir.exists("Three.s2l"));
		press("", "preset Three");
		press("Delete");
		QVERIFY(!dir.exists("Three.s2l"));
		QCOMPARE(bass->getThreshold(), 0.8);
		QTRY_VERIFY(!item("preset Three"));

		// a file that is no preset is not loaded silently:
		QFile broken(dir.filePath("broken.s2l"));
		QVERIFY(broken.open(QIODevice::WriteOnly) && broken.write("nothing") > 0);
		broken.close();
		QTRY_VERIFY(button(item("preset broken"), "broken"));
		press("broken", "preset broken");
		QCOMPARE(error(), QString("This file could not be loaded"));
		QCOMPARE(bass->getThreshold(), 0.8);

		press("Reset...");
		QCOMPARE(bass->getThreshold(), 0.8);
		press("Reset");
		QCOMPARE(bass->getThreshold(), 0.5);
		c().undo();
		QCOMPARE(bass->getThreshold(), 0.8);

		// opening it again keeps the window:
		click(window, named(window, "presetButton"));
		QVERIFY(dialog && dialog->isVisible());
		QCOMPARE(TestAccess::dialogs(c()).value(url), static_cast<QObject*>(dialog));
		press("Close");
		QTRY_VERIFY(!dialog);
		QVERIFY(dir.removeRecursively());
	}

	// what a trigger sends can be seen, chosen and tested without showing the values
	void triggerColumns()
	{
		TriggerGuiController& bass = *c().m_bassController;
		QQuickWindow* window = openMainWindow();
		QVERIFY(window);
		bass.setOscMessages("", "", "", 0, 1, "");
		QVERIFY(!c().getTriggerValuesVisible());
		QQuickItem* sends = named(window, "sendsButton");  // the first one belongs to Bass
		QQuickItem* test = named(window, "testButton");
		QVERIFY(sends->isVisible() && test->isVisible());
		QCOMPARE(sends->property("target").toString(), QString("Not assigned"));
		QVERIFY(!test->isEnabled());

		const QString url = "qrc:/qml/OscMessageDialog.qml";
		click(window, sends);
		QTRY_VERIFY(TestAccess::dialogs(c()).contains(url));
		delete TestAccess::dialogs(c()).take(url);

		bass.setOscMessages("/t/on", "/t/off", "", 0, 1, "Sub 1");
		QCOMPARE(sends->property("target").toString(), QString("Sub 1"));
		QCOMPARE(sends->property("mode").toString(), QString("Switch"));
		QVERIFY(test->isEnabled());
		m_app->sent();
		// The button is released when the mouse leaves it. On Windows, the real mouse is somewhere else and
		// does that at any time, so the button is held with the keyboard:
		window->requestActivate();
		QVERIFY(QTest::qWaitForWindowActive(window));
		QTest::qWait(100);  // closing the dialog above can also cause mouse events
		test->forceActiveFocus();
		QTest::keyPress(window, Qt::Key_Space);
		QCOMPARE(m_app->sent(), QStringList({"/t/on"}));
		// what was switched on is switched off, even if the trigger was changed in the meantime:
		bass.setOscMessages("", "", "/t/level=", 0.25, 0.75, "Sub 2");
		QTest::keyRelease(window, Qt::Key_Space);
		QCOMPARE(m_app->sent(), QStringList({"/t/off"}));

		QCOMPARE(sends->property("mode").toString(), QString("Level"));
		click(window, test);
		QStringList sent = m_app->sent();
		QCOMPARE(sent.size(), 2);
		QVERIFY2(isSame(sent[0], "/t/level=0.75") && isSame(sent[1], "/t/level=0.25"), qPrintable(sent.join(" ")));

		// loading a preset updates the button:
		QVERIFY(c().savePresetAs(m_app->path("level.s2l")));
		bass.setOscMessages("", "", "", 0, 1, "");
		QCOMPARE(sends->property("target").toString(), QString("Not assigned"));
		c().loadPreset(m_app->path("level.s2l"));
		QCOMPARE(sends->property("target").toString(), QString("Sub 2"));
		QCOMPARE(sends->property("mode").toString(), QString("Level"));
		QVERIFY(test->isEnabled());

		// all triggers can be muted at once:
		QList<TriggerGuiController*> triggers{&bass, c().m_loMidController, c().m_hiMidController,
					c().m_highController, c().m_envelopeController, c().m_silenceController};
		c().m_highController->setMute(true);
		for (bool mute : {true, false}) {
			QQuickItem* button = findItem(window->contentItem(), [&](QQuickItem* i) {
				return i->property("text").toString() == (mute ? "Mute all" : "Unmute all"); });
			QVERIFY(button);
			click(window, button);
			for (auto* trigger : triggers) QCOMPARE(trigger->getMute(), mute);
		}
	}

	// the values and the divider are remembered, and everything fits into the window
	void windowLayout()
	{
		c().setTriggerValuesVisible(true);
		c().setTriggerAreaHeight(430);
		c().savePresetIndependentSettings();
		m_app.reset(new TestApp);
		QVERIFY(!c().getTriggerValuesVisible());
		c().loadPresetIndependentSettings();
		QVERIFY(c().getTriggerValuesVisible());
		QCOMPARE(c().getTriggerAreaHeight(), 430);

		QQuickWindow* window = openMainWindow();
		QVERIFY(window);
		auto area = [&] {
			return findItem(window->contentItem(), [](QQuickItem* i) {
				return QString(i->metaObject()->className()).startsWith("TriggerSettingsArea"); }); };
		// the chosen height comes back when there is enough space again:
		for (int height : {1000, 760, 1000}) {
			window->resize(1200, height);
			QTest::qWait(100);
			if (height == 1000) QTRY_COMPARE(qRound(area()->height()), 430);
			else QTRY_VERIFY(area()->height() < 430);
		}

		auto outside = [&] {
			QStringList result;
			const QRectF visible(QPointF(), QSizeF(window->contentItem()->width(), window->contentItem()->height()));
			findItem(window->contentItem(), [&](QQuickItem* i) {
				if (i->isVisible() && !i->property("text").toString().isEmpty() && i->width() > 0) {
					QRectF rect = i->mapRectToScene(QRectF(0, 0, i->width(), i->height()));
					if (!visible.adjusted(-1, -1, 1, 1).contains(rect)) result << i->property("text").toString();
				}
				return false;
			});
			return result;
		};
		for (QSize size : {QSize(1200, 800), QSize(1000, 732)}) {
			for (bool values : {true, false}) {
				window->resize(size);
				c().setTriggerValuesVisible(values);
				TestAccess::setModified(c(), true);  // with the Save button
				emit c().presetChangedButNotSavedChanged();
				QTest::qWait(100);
				// the height is updated later (Qt.callLater), which can take longer than that on a slow computer:
				QTRY_VERIFY2(outside().isEmpty(), qPrintable(QString("outside at %1 x %2: %3")
						.arg(size.width()).arg(size.height()).arg(outside().join(", "))));
			}
		}

		// the divider is dragged by the user:
		window->resize(1200, 1000);
		QTest::qWait(100);
		QTRY_COMPARE(qRound(area()->height()), 430);
		const int before = qRound(area()->height());
		QPoint handle = area()->mapToScene(QPointF(300, -10)).toPoint();
		QTest::mousePress(window, Qt::LeftButton, Qt::NoModifier, handle);
		for (int y = 10; y <= 50; y += 10) QTest::mouseMove(window, handle + QPoint(0, y));
		QTest::mouseRelease(window, Qt::LeftButton, Qt::NoModifier, handle + QPoint(0, 50));
		QVERIFY2(area()->height() < before - 20, qPrintable(QString::number(area()->height())));
		QCOMPARE(c().getTriggerAreaHeight(), qRound(area()->height()));

		// the small window only has the tempo, and doesn't change the divider:
		const int height = c().getTriggerAreaHeight();
		for (bool minimal : {true, false}) {
			window->setProperty("minimalMode", minimal);
			QTest::qWait(100);
			QCOMPARE(named(window, "outputButton")->isVisible(), !minimal);
			QCOMPARE(area()->isVisible(), !minimal);
			QCOMPARE(window->width(), minimal ? 160 : 1200);
		}
		QCOMPARE(c().getTriggerAreaHeight(), height);
		window->resize(1200, 1000);
		QTest::qWait(100);
		QTRY_COMPARE(qRound(area()->height()), height);
		QSettings().clear();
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

	// without live view nothing is drawn all the time, and the triggers light up instead
	void liveView()
	{
		c().initBeforeQmlIsLoaded();
		c().setAutoBpm(false);
		c().setWaveformVisible(true);
		m_app->engine->load(QUrl("qrc:/qml/main.qml"));
		auto* window = qobject_cast<QQuickWindow*>(m_app->engine->rootObjects().value(0));
		QVERIFY(window);
		auto plots = [&] {
			int count = 0;
			findItem(window->contentItem(), [&](QQuickItem* i) { count += qobject_cast<PlotItem*>(i) && i->isVisible(); return false; });
			return count;
		};
		auto tile = [&](const QString& name) {
			return findItem(window->contentItem(), [&](QQuickItem* i) {
				return i->objectName() == "triggerTile" && i->property("name").toString() == name; });
		};
		QQuickItem* checkBox = findItem(window->contentItem(), [](QQuickItem* i) {
			return i->property("text").toString() == "Live View" && i->property("checked").isValid(); });
		QObject* item = menuItem(window, "Live View");
		QVERIFY(checkBox && item);
		QSignalSpy updates(&c(), &MainController::displayUpdate);
		QTRY_VERIFY(updates.count() > 3);
		QCOMPARE(plots(), 2);
		QVERIFY(!tile("Bass"));
		QVERIFY(TestAccess::bpmTimerIsActive(c()));

		TestAccess::setModified(c(), false);
		QMetaObject::invokeMethod(item, "trigger");
		QVERIFY(!c().getLiveView());
		QVERIFY(!checkBox->property("checked").toBool());
		QVERIFY(!TestAccess::bpmTimerIsActive(c()));  // only the waveform needed it
		QVERIFY(!c().getPresetChangedButNotSaved());  // belongs to the computer, not to the preset
		QCOMPARE(plots(), 0);
		updates.clear();
		QTest::qWait(150);
		QCOMPARE(updates.count(), 0);

		// a trigger that is active for a very short time can still be seen:
		QQuickItem* bass = tile("Bass");
		QVERIFY(bass);
		QVERIFY(!bass->property("lit").toBool());
		TriggerFilter& filter = TestAccess::bass(c()).getTriggerFilter();
		filter.triggerOn();
		QTRY_VERIFY(c().m_bassController->getActive());
		filter.triggerOff();
		QTRY_VERIFY(!c().m_bassController->getActive());
		QVERIFY(bass->property("lit").toBool());
		QTRY_VERIFY(!bass->property("lit").toBool());
		c().m_bassController->setMute(true);
		QVERIFY(bass->property("muted").toBool());
		filter.triggerOn();
		QTRY_VERIFY(c().m_bassController->getActive());
		QVERIFY(!bass->property("lit").toBool());
		filter.triggerOff();

		// the setting is remembered:
		c().savePresetIndependentSettings();
		QMetaObject::invokeMethod(item, "trigger");
		QVERIFY(c().getLiveView() && checkBox->property("checked").toBool());
		QCOMPARE(plots(), 2);
		c().loadPresetIndependentSettings();
		QVERIFY(!c().getLiveView());
		QVERIFY(!item->property("checked").toBool());
		QSettings().clear();
	}

	void graphicsSetting()
	{
		const QByteArray environment = qgetenv("QT_OPENGL");
		qunsetenv("QT_OPENGL");
		QSettings().remove("useOpenGl");
		QVERIFY(!c().getUseOpenGl());
		QVERIFY(MainController::shouldUseDirect3D());

		QQuickItem* box = findItem(contentItem(open("SettingsDialog")), [](QQuickItem* i) { return i->objectName() == "graphics"; });
		QVERIFY(box);
		QCOMPARE(box->property("currentIndex").toInt(), 0);
		QVERIFY(!QSettings().contains("useOpenGl"));  // opening the dialog changes nothing
		box->setProperty("currentIndex", 1);
		QVERIFY(c().getUseOpenGl());
		QVERIFY(!MainController::shouldUseDirect3D());

		// Qt's own variable has priority:
		box->setProperty("currentIndex", 0);
		QVERIFY(MainController::shouldUseDirect3D());
		qputenv("QT_OPENGL", "desktop");
		QVERIFY(!MainController::shouldUseDirect3D());
		environment.isEmpty() ? qunsetenv("QT_OPENGL") : qputenv("QT_OPENGL", environment);
		QSettings().clear();
	}

	// both ways to draw a graph, with and without graphics card
	void graphs()
	{
		PlotItem plot;
		plot.setSize(QSizeF(400, 100));
		plot.setSource(&c());
		for (int type : {PlotItem::Spectrum, PlotItem::Waveform}) {
			plot.setProperty("type", type);
			const PlotItem::Vertices vertices = plot.createVertices();
			QVERIFY(vertices.size() >= 6);
			QCOMPARE(vertices.size() % 3, 0);
			for (const auto& v : vertices) {
				QVERIFY(v.x >= -1.01f && v.x <= 401.01f);
				QVERIFY(v.y >= -1.01f && v.y <= 101.01f);
			}
			QCOMPARE(plot.createImage(2).size(), QSize(800, 200));
		}
	}

	void menuShortcuts()
	{
		c().savePresetAs(m_app->path("Show.s2l"));
		m_app->engine->load(QUrl("qrc:/qml/main.qml"));
		auto* window = qobject_cast<QQuickWindow*>(m_app->engine->rootObjects().value(0));
		QVERIFY(window);
		window->requestActivate();
		QVERIFY(QTest::qWaitForWindowActive(window));

		auto key = [&](const char* text) { return QKeySequence(menuItem(window, text)->property("shortcut").toString(), QKeySequence::NativeText); };
		QCOMPARE(key("Open..."), QKeySequence(Qt::CTRL + Qt::Key_O));
		QCOMPARE(key("Save"), QKeySequence(Qt::CTRL + Qt::Key_S));
		QCOMPARE(key("Save As..."), QKeySequence(Qt::CTRL + Qt::SHIFT + Qt::Key_S));

		// Save writes to the loaded preset:
		c().setFftCompression(1.7);
		QVERIFY(c().getPresetChangedButNotSaved());
		QTest::keyClick(window, Qt::Key_S, Qt::ControlModifier);
		QTRY_VERIFY(!c().getPresetChangedButNotSaved());
		QSettings saved(m_app->path("Show.s2l"), QSettings::IniFormat);
		QVERIFY(qAbs(saved.value("fftCompression").toDouble() - 1.7) < 1e-6);

		// Open and Save As show a file dialog, close it again:
		QStringList titles;
		QTimer closer;
		connect(&closer, &QTimer::timeout, this, [&] {
			auto* dialog = qobject_cast<QFileDialog*>(QApplication::activeModalWidget());
			if (!dialog) return;
			titles << dialog->windowTitle();
			dialog->reject();
		});
		closer.start(20);
		QMetaObject::invokeMethod(menuItem(window, "Open..."), "trigger");
		QTRY_COMPARE(titles, QStringList({"Open Preset"}));
		QMetaObject::invokeMethod(menuItem(window, "Save As..."), "trigger");
		QTRY_COMPARE(titles, QStringList({"Open Preset", "Save Preset As"}));

		// Open doesn't ask about unsaved changes, because loading can be undone:
		c().setFftCompression(1.8);
		QMetaObject::invokeMethod(menuItem(window, "Open..."), "trigger");
		QTRY_COMPARE(titles.size(), 3);
		QVERIFY(c().getPresetChangedButNotSaved());
	}

	// everything needed to run a show, without the settings and graphs
	void showView()
	{
		QDir dir(c().getPresetDirectory());
		QVERIFY(dir.path().contains("Sound2LightTests"));
		QVERIFY(dir.removeRecursively() && dir.mkpath("."));
		auto* bass = c().m_bassController;
		bass->setOscMessages("/t/on", "/t/off", "", 0, 1, "Sub 1");
		bass->setThreshold(0.6);
		QCOMPARE(c().saveNewPreset("One"), QString());
		bass->setThreshold(0.7);
		QCOMPARE(c().saveNewPreset("Two"), QString());

		QQuickWindow* window = openMainWindow();
		QVERIFY(window);
		c().setAutoBpm(false);
		auto visibleItem = [&](const std::function<bool(QQuickItem*)>& matches) {
			return findItem(window->contentItem(), [&](QQuickItem* i) { return i->isVisible() && matches(i); }); };
		auto isType = [&](const char* type) {
			return visibleItem([&](QQuickItem* i) { return QString(i->metaObject()->className()).startsWith(type); }); };
		auto tile = [&](const QString& name) {
			return visibleItem([&](QQuickItem* i) { return i->objectName() == "triggerTile" && i->property("name").toString() == name; }); };
		auto shows = [&](QQuickItem* item, const QString& text) {
			return findItem(item, [&](QQuickItem* i) { return i->isVisible() && i->property("text").toString() == text; }) != nullptr; };
		QVERIFY(isType("TriggerSettingsArea") && isType("SpectrumWithControls"));
		const int chosenHeight = c().getTriggerAreaHeight();
		QTRY_COMPARE(isType("TriggerSettingsArea")->height(), qreal(chosenHeight));  // set shortly after the window has opened
		const qreal areaHeight = isType("TriggerSettingsArea")->height();

		TestAccess::setModified(c(), false);
		click(window, named(window, "viewButton"));
		QVERIFY(c().getShowView());
		QVERIFY(!c().getPresetChangedButNotSaved());  // belongs to the computer
		QTest::qWait(100);
		QVERIFY(!isType("TriggerSettingsArea") && !isType("SpectrumWithControls") && !isType("SliderWithIndicator"));
		QVERIFY(!named(window, "outputButton")->isVisible());

		// it saves processing power, live view itself stays as it was:
		QVERIFY(c().getLiveView() && !c().getGraphsVisible());
		QVERIFY(!TestAccess::bpmTimerIsActive(c()));
		QSignalSpy updates(&c(), &MainController::displayUpdate);
		QTest::qWait(150);
		QCOMPARE(updates.count(), 0);
		QVERIFY(!menuItem(window, "Live View")->property("enabled").toBool());

		// a click on a tile mutes:
		QVERIFY(tile("Bass"));
		QVERIFY(shows(tile("Bass"), "Sub 1") && shows(tile("Bass"), "Ready"));
		QVERIFY(shows(tile("High"), "Not assigned"));
		TriggerFilter& filter = TestAccess::bass(c()).getTriggerFilter();
		filter.triggerOn();
		QTRY_VERIFY(tile("Bass")->property("lit").toBool());
		QVERIFY(shows(tile("Bass"), "On"));
		m_app->sent();
		click(window, tile("Bass"));
		QVERIFY(bass->getMute());
		QCOMPARE(m_app->sent(), QStringList("/t/off"));  // what is on is released
		QVERIFY(!tile("Bass")->property("lit").toBool());
		QVERIFY(shows(tile("Bass"), "Muted"));
		filter.triggerOff();
		click(window, tile("Bass"));
		QVERIFY(!bass->getMute());
		bass->setOscMessages("/t/on", "/t/off", "", 0, 1, "Sub 2");
		QVERIFY(shows(tile("Bass"), "Sub 2"));

		// output:
		click(window, named(window, "showOutputButton"));
		QVERIFY(!c().getOscEnabled());
		QVERIFY(shows(tile("Bass"), "Output off"));
		click(window, named(window, "showOutputButton"));
		QVERIFY(c().getOscEnabled());

		// presets, with unsaved changes:
		QTRY_VERIFY(visibleItem([](QQuickItem* i) { return i->objectName() == "show preset One"; }));
		QTest::qWait(50);
		click(window, named(window, "show preset One"));
		QCOMPARE(c().getPresetName(), QString("One"));
		QCOMPARE(bass->getThreshold(), 0.6);
		QVERIFY(named(window, "show preset One")->property("highlighted").toBool());
		QVERIFY(!named(window, "show preset Two")->property("highlighted").toBool());

		// tapping replaces Auto BPM, and the button beside it brings it back:
		click(window, named(window, "autoBpmButton"));
		QVERIFY(c().getAutoBpm());
		for (int i = 0; i < 4; ++i) {
			click(window, named(window, "tapButton"));
			QTest::qWait(400);
		}
		QVERIFY(!c().getAutoBpm());
		QTRY_VERIFY(!named(window, "tapButton")->property("tempo").toString().isEmpty());
		QCOMPARE(named(window, "tapButton")->property("source").toString(), QString("Manual"));

		// it is remembered:
		c().savePresetIndependentSettings();
		QMetaObject::invokeMethod(menuItem(window, "Show View"), "trigger");
		QVERIFY(!c().getShowView());
		QVERIFY(c().getGraphsVisible());
		QTRY_VERIFY(updates.count() > 3);
		QVERIFY(isType("TriggerSettingsArea") && isType("SpectrumWithControls"));
		QTRY_COMPARE(isType("TriggerSettingsArea")->height(), areaHeight);
		QCOMPARE(c().getTriggerAreaHeight(), chosenHeight);
		QVERIFY(named(window, "outputButton")->isVisible());
		c().loadPresetIndependentSettings();
		QVERIFY(c().getShowView());
		QVERIFY(menuItem(window, "Show View")->property("checked").toBool());

		// the small tempo window can't be combined with it:
		c().setShowView(false);
		window->setProperty("minimalMode", true);
		c().setShowView(true);
		QVERIFY(!window->property("minimalMode").toBool());
		QTRY_VERIFY(tile("Bass"));
		QSettings().clear();
		QVERIFY(dir.removeRecursively());
	}

	// the effect that is kept on the beat
	void effectSync()
	{
		SyncController& all = TestAccess::sync(c());
		QQuickWindow* window = openMainWindow();
		QVERIFY(window);
		c().setAutoBpm(false);
		c().setBPM(120);

		// without an effect, the button opens the settings instead of sending something:
		QCOMPARE(named(window, "resyncButton")->property("text").toString(), QString("Sync Effects..."));
		click(window, named(window, "resyncButton"));
		QVERIFY(!all.isActive());
		QObject* dialog = TestAccess::dialogs(c()).value("qrc:/qml/EffectSyncDialog.qml");
		QVERIFY(dialog && dialog->property("visible").toBool());
		auto item = [&](const QString& name) {
			return findItem(contentItem(dialog), [&](QQuickItem* i) { return i->objectName() == name; }); };
		auto text = [&](const QString& name) { return item(name)->property("text").toString(); };
		auto set = [&](const QString& name, double value) {
			c().setPropertyWithoutChangingBindings(QVariant::fromValue(item(name)), "value", value); };
		QVERIFY(!item("dialogResyncButton")->isEnabled() && !item("syncDetails")->isVisible());
		QCOMPARE(text("syncStatus"), QString("Add an effect to begin"));

		// the effects that already follow the tempo can be used:
		QVERIFY(!item("syncImport")->isEnabled());
		c().setBPMOscCommands({"/eos/user/0/newcmd/Effect/901/BPM/<BPM1-8>/#"});
		QTRY_VERIFY(item("syncImport")->isEnabled());
		QMetaObject::invokeMethod(item("syncImport"), "clicked");
		QCOMPARE(all.getCount(), 1);
		QCOMPARE(item("syncEffect")->property("value").toDouble(), 901.0);
		QCOMPARE(item("syncSpeed")->property("currentText").toString(), QString("1/8 (1 cycle in 8 beats)"));
		QCOMPARE(text("syncStatus"), QString("Finish the settings of the effect"));

		QMetaObject::invokeMethod(item("syncAdd"), "clicked");
		QCOMPARE(all.getCount(), 2);
		EffectSync& sync = *all.getEffects()[1];  // the new one is selected
		set("syncEffect", 916);
		set("syncSubmaster", 9);
		QCOMPARE(sync.getEffect(), 916.0);
		QCOMPARE(sync.getSubmaster(), 9);
		QCOMPARE(all.getEffects()[0]->getEffect(), 901.0);
		QCOMPARE(sync.getSpeed(), QString("1/4"));
		QCOMPARE(text("syncBpm"), QString("120.0 BPM, effect at 30.0 BPM\nOne beat for each of 4 lights"));
		QMetaObject::invokeMethod(item("syncSpeed"), "activated", Q_ARG(int, 1));
		QCOMPARE(sync.getSpeed(), QString("1/8"));
		QCOMPARE(text("syncBpm"), QString("120.0 BPM, effect at 15.0 BPM\nOne beat for each of 8 lights"));

		// selecting another one must not change any of them:
		const QVariantMap state = all.getState();
		dialog->setProperty("selected", 0);
		QCOMPARE(item("syncEffect")->property("value").toDouble(), 901.0);
		QCOMPARE(item("syncSubmaster")->property("value").toDouble(), 0.0);
		dialog->setProperty("selected", 1);
		QCOMPARE(item("syncEffect")->property("value").toDouble(), 916.0);
		QCOMPARE(all.getState(), state);

		// only the fields of the chosen way are shown:
		QVERIFY(item("syncSubmaster")->isVisible() && !item("syncChannels")->isVisible());
		sync.setRestart("channels");
		QVERIFY(!item("syncSubmaster")->isVisible() && item("syncChannels")->isVisible());
		sync.setChannels("1 Thru 4");
		QCOMPARE(text("syncChannels"), QString("1 Thru 4"));

		// changes made elsewhere are shown, also after editing here:
		sync.setEffect(5); sync.setSpeed("2/1");
		QCOMPARE(item("syncEffect")->property("value").toDouble(), 5.0);
		QCOMPARE(item("syncSpeed")->property("currentText").toString(), QString("2x (2 cycles per beat)"));

		// everything fits into the window:
		QQuickItem* last = item("syncStop");
		QQuickItem* content = contentItem(dialog);
		content->setSize(QSizeF(content->implicitWidth(), content->implicitHeight()));  // the window has no size without a screen
		QVERIFY(last->mapToItem(content, QPointF(0, last->height())).y() <= content->height() - 5);
		QQuickItem* details = item("syncLater");
		for (const char* restart : {"none", "messages", "channels", "submaster"}) {
			sync.setRestart(restart);
			QTest::qWait(20);
			QVERIFY(details->mapToItem(content, QPointF(0, details->height())).y() <= item("syncRenew")->mapToItem(content, QPointF()).y());
		}

		// by hand:
		QCOMPARE(text("syncStatus"), QString("Press Resync on the first beat"));
		QVERIFY(text("syncHint").startsWith("Auto BPM is off"));
		QCOMPARE(named(window, "resyncButton")->property("text").toString(), QString("Resync"));
		click(window, named(window, "resyncButton"));
		QVERIFY(sync.isActive());
		QCOMPARE(text("syncStatus"), QString("Following the tempo"));
		QVERIFY(named(window, "resyncButton")->property("highlighted").toBool());
		QMetaObject::invokeMethod(item("syncStop"), "clicked");
		QVERIFY(!sync.isActive());
		window->requestActivate();  // the settings window has the keyboard until then
		QTRY_VERIFY(window->isActive());
		QTest::keyClick(window, Qt::Key_R);
		QVERIFY(sync.isActive());
		c().toggleBPMMute();
		QCOMPARE(text("syncStatus"), QString("The tempo is muted"));
		c().toggleBPMMute();
		c().setOscEnabled(false);
		QCOMPARE(text("syncStatus"), QString("The output is off, or not connected"));
		c().setOscEnabled(true);
		QVERIFY(text("syncStatus").startsWith("Press Resync"));

		// with Auto BPM:
		c().setAutoBpm(true);
		QCOMPARE(text("syncStatus"), QString("Looking for the beat..."));  // the last tempo is kept until then
		QVERIFY(text("syncHint").startsWith("Only needed"));
		all.setAutomatic(false);
		QVERIFY(!item("syncAutomatic")->property("checked").toBool());
		QVERIFY(text("syncHint").startsWith("Press it"));
		c().setAutoBpm(false);

		QMetaObject::invokeMethod(item("syncRenew"), "activated", Q_ARG(int, 0));
		QCOMPARE(all.getRenewMinutes(), 0);
		QMetaObject::invokeMethod(item("syncRemove"), "clicked");
		QCOMPARE(all.getCount(), 1);
		QCOMPARE(item("syncEffect")->property("value").toDouble(), 901.0);

		// in the show view, the button is only there if an effect is chosen:
		c().setShowView(true);
		QTRY_VERIFY(named(window, "showResyncButton"));
		QVERIFY(named(window, "showResyncButton")->isVisible());
		all.removeEffect(0);
		QVERIFY(!named(window, "showResyncButton")->isVisible());
		c().setShowView(false);
	}

	void tapButton()
	{
		SyncController& all = TestAccess::sync(c());
		QObject* dialog = open("TapButtonDialog");
		QVERIFY(dialog);
		auto item = [&](const QString& name) {
			return findItem(contentItem(dialog), [&](QQuickItem* i) { return i->objectName() == name; }); };
		auto text = [&] { return item("tapText")->property("text").toString(); };
		QCOMPARE(text(), QString("Enter the number of the macro."));
		c().setPropertyWithoutChangingBindings(QVariant::fromValue(item("tapMacro")), "value", 101);
		c().setPropertyWithoutChangingBindings(QVariant::fromValue(item("tapDelay")), "value", 95);
		QCOMPARE(all.getTapMacro(), 101);
		QCOMPARE(all.getTapDelay(), 95);
		QVERIFY(text().contains("Fire macro 101"));
		emit c().consoleTapped();
		QVERIFY(text().startsWith("Last press received at "));
		c().setOscInputEnabled(false);
		QTRY_VERIFY(text().startsWith("OSC Input is off"));
		c().setOscInputEnabled(true);
		QQuickItem* content = contentItem(dialog);
		content->setSize(QSizeF(content->implicitWidth(), content->implicitHeight()));
		QTest::qWait(20);
		const qreal bottom = item("tapClose")->mapToItem(content, QPointF(0, item("tapClose")->height())).y();
		QVERIFY2(bottom <= content->height() - 5, qPrintable(QString::number(bottom)));
	}

	// a muted trigger must not light up, and its button must show the state
	void mutedTrigger()
	{
		m_app->engine->load(QUrl("qrc:/qml/main.qml"));
		auto* window = qobject_cast<QQuickWindow*>(m_app->engine->rootObjects().value(0));
		QVERIFY(window);
		TriggerGuiController* trigger = c().m_bassController;
		auto items = [&](const QString& type) {
			QList<QQuickItem*> result;
			findItem(window->contentItem(), [&](QQuickItem* i) {
				if (QString(i->metaObject()->className()).startsWith(type)) result << i;
				return false;
			});
			return result;
		};
		auto lit = [&](const QString& type, const char* controller) {
			for (QQuickItem* i : items(type)) {
				if (i->property(controller).value<QObject*>() == trigger) return int(i->property("lit").toBool());
			}
			return -1;  // not found
		};
		auto mutedButtons = [&] {
			int count = 0;
			for (QQuickItem* i : items("MuteButton")) count += i->property("muted").toBool();
			return count;
		};
		QCOMPARE(items("MuteButton").size(), 7);  // six triggers and the tempo
		trigger->setMute(false);
		const int before = mutedButtons();
		TestAccess::bass(c()).getTriggerFilter().triggerOn();
		QTRY_VERIFY(trigger->getActive());
		QCOMPARE(lit("BandpassPreviewInSpectrum", "bandpassController"), 1);
		QCOMPARE(lit("TriggerLight", "triggerController"), 1);
		trigger->toggleMute();
		QVERIFY(trigger->getActive());
		QCOMPARE(lit("BandpassPreviewInSpectrum", "bandpassController"), 0);
		QCOMPARE(lit("TriggerLight", "triggerController"), 0);
		QCOMPARE(mutedButtons(), before + 1);
		trigger->toggleMute();
		QCOMPARE(lit("BandpassPreviewInSpectrum", "bandpassController"), 1);
		QCOMPARE(mutedButtons(), before);
		c().toggleBPMMute();
		QCOMPARE(mutedButtons(), before + 1);
	}

	// the keys used in an open menu must not change the tempo, and Escape only closes or cancels
	void menuKeepsKeys()
	{
		m_app->engine->load(QUrl("qrc:/qml/main.qml"));
		auto* window = qobject_cast<QQuickWindow*>(m_app->engine->rootObjects().value(0));
		QVERIFY(window);
		window->requestActivate();
		QVERIFY(QTest::qWaitForWindowActive(window));
		QObject* bar = window->property("menuBar").value<QObject*>();
		bool before = c().getAutoBpm();
		bar->setProperty("menuIsOpen", true);
		QTest::keyClick(window, Qt::Key_B, Qt::ControlModifier);
		QCOMPARE(c().getAutoBpm(), before);
		bar->setProperty("menuIsOpen", false);
		QTest::keyClick(window, Qt::Key_Escape);
		QCOMPARE(c().getAutoBpm(), before);
		QTest::keyClick(window, Qt::Key_B, Qt::ControlModifier);
		QCOMPARE(c().getAutoBpm(), !before);
	}

	static QQuickItem* number(QObject* root, const QString& label)
	{
		return findItem(qobject_cast<QQuickItem*>(root), [&](QQuickItem* i) {
			return QString(i->metaObject()->className()).startsWith("NumericInput") && i->property("label").toString() == label; });
	}

	static void wheel(QQuickWindow* window, QQuickItem* item, int angle)
	{
		const QPoint pos = centre(item);
		QWheelEvent event(pos, window->mapToGlobal(pos), QPoint(), QPoint(0, angle), Qt::NoButton, Qt::NoModifier, Qt::NoScrollPhase, false);
		QCoreApplication::sendEvent(window, &event);
	}

	// numbers can be typed, stepped and reset
	void editNumbers()
	{
		c().setTriggerValuesVisible(true);
		QQuickWindow* window = openMainWindow();
		QVERIFY(window);
		window->requestActivate();
		QVERIFY(QTest::qWaitForWindowActive(window));
		TriggerGuiController& bass = *c().m_bassController;
		QQuickItem* frequency = number(window->contentItem(), "Bass Frequency");
		QQuickItem* delay = number(window->contentItem(), "Bass On Delay");
		QVERIFY(frequency && delay);
		auto type = [&](const QString& text) { for (QChar ch : text) QTest::keyClick(window, ch.toLatin1()); };
		auto editing = [](QQuickItem* i) { return i->property("editing").toBool(); };

		// the wheel does nothing before the number was clicked:
		wheel(window, frequency, 120);
		QCOMPARE(bass.getMidFreq(), 80);

		// typing applies the value with Enter, which is the key to tap the tempo otherwise:
		c().setAutoBpm(true);
		click(window, frequency);
		QVERIFY(editing(frequency));
		type("250");
		QCOMPARE(bass.getMidFreq(), 80);
		QTest::keyClick(window, Qt::Key_Return);
		QCOMPARE(bass.getMidFreq(), 250);
		QVERIFY(!editing(frequency));
		QVERIFY(c().getAutoBpm());  // not tapped
		QTest::keyClick(window, Qt::Key_Return);
		QVERIFY(!c().getAutoBpm());

		// Escape restores the value, and limits are respected:
		QTest::qWait(QApplication::doubleClickInterval() + 50);
		click(window, frequency);
		type("99");
		QTest::keyClick(window, Qt::Key_Escape);
		QCOMPARE(bass.getMidFreq(), 250);
		QTest::qWait(QApplication::doubleClickInterval() + 50);
		click(window, frequency);
		type("99999");
		// a click somewhere else applies it:
		click(window, delay);
		QCOMPARE(bass.getMidFreq(), 22050);
		QVERIFY(editing(delay) && !editing(frequency));

		type("0,3");
		QTest::keyClick(window, Qt::Key_Up);
		QCOMPARE(bass.getOnDelay(), 0.4);
		QTest::keyClick(window, Qt::Key_Down);
		QTest::keyClick(window, Qt::Key_Down);
		QCOMPARE(bass.getOnDelay(), 0.2);
		wheel(window, delay, 60);  // a touchpad
		QCOMPARE(bass.getOnDelay(), 0.2);
		wheel(window, delay, 60);
		QCOMPARE(bass.getOnDelay(), 0.3);
		QTRY_VERIFY(findItem(delay, [](QQuickItem* i) { return i->objectName() == "stepDown"; }));
		click(window, findItem(delay, [](QQuickItem* i) { return i->objectName() == "stepDown"; }));
		QCOMPARE(bass.getOnDelay(), 0.2);
		click(window, findItem(delay, [](QQuickItem* i) { return i->objectName() == "stepUp"; }));
		QCOMPARE(bass.getOnDelay(), 0.3);
		QVERIFY(editing(delay));

		// a double click sets the default:
		QTest::qWait(QApplication::doubleClickInterval() + 50);
		QTest::mouseDClick(window, Qt::LeftButton, Qt::NoModifier, centre(frequency));
		QCOMPARE(bass.getMidFreq(), 80);
		QTest::keyClick(window, Qt::Key_Escape);

		// the display still follows the setting after all this:
		bass.setMidFreq(123);
		QCOMPARE(frequency->property("value").toInt(), 123);
		bass.setOnDelay(1.5);
		QCOMPARE(delay->property("value").toDouble(), 1.5);
	}

	// a finger can't type, so it gets the keypad
	void touchOpensKeypad()
	{
		c().setTriggerValuesVisible(true);
		QQuickWindow* window = openMainWindow();
		QVERIFY(window);
		QQuickItem* frequency = number(window->contentItem(), "Bass Frequency");
		auto keypads = [] {
			int count = 0;
			for (QWindow* w : QGuiApplication::allWindows()) count += w->isVisible() && w->width() == 152;
			return count;
		};
		QCOMPARE(keypads(), 0);
		QTouchDevice* screen = QTest::createTouchDevice();
		QTest::touchEvent(window, screen).press(0, centre(frequency), window);
		QTest::touchEvent(window, screen).release(0, centre(frequency), window);
		QTRY_COMPARE(keypads(), 1);
		QVERIFY(!frequency->property("editing").toBool());
	}

	// the buttons follow when their change is undone
	void undoSwitches()
	{
		QQuickWindow* window = openMainWindow();
		QVERIFY(window);
		auto withText = [&](const QString& text) { return findItem(window->contentItem(), [&](QQuickItem* i) {
			return i->isVisible() && i->property("text").toString() == text; }); };
		QQuickItem* undo = named(window, "undoButton");
		QVERIFY(withText("Output on"));
		click(window, withText("Output on"));
		QVERIFY(withText("Output off") && !c().getOscEnabled());
		QCOMPARE(undo->property("tooltip").toString(), QString("Undo Output off"));
		click(window, undo);
		QVERIFY(withText("Output on") && c().getOscEnabled());

		click(window, withText("Mute all"));
		QVERIFY(withText("Unmute all") && c().m_highController->getMute());
		click(window, undo);
		QVERIFY(withText("Mute all") && !c().m_highController->getMute());

		c().setAutoBpm(true);
		QQuickItem* autoBpm = findItem(window->contentItem(), [](QQuickItem* i) {
			return i->property("text").toString() == "Auto BPM" && i->property("checked").isValid(); });
		QVERIFY(autoBpm && autoBpm->property("checked").toBool());
		c().setBPM(133);
		QVERIFY(!autoBpm->property("checked").toBool());
		click(window, undo);
		QVERIFY(c().getAutoBpm() && autoBpm->property("checked").toBool());
		click(window, named(window, "redoButton"));
		QVERIFY(!autoBpm->property("checked").toBool());
		QTRY_VERIFY_WITH_TIMEOUT(withText("133.0"), 500);
	}

	// what was typed must be part of the message, although the buttons don't take the focus
	void numbersInMessages()
	{
		m_app->engine->load(QUrl("qrc:/qml/main.qml"));
		auto* bass = c().m_bassController;
		QObject* dialog = open("OscMessageDialog", "trigger", triggerColumn(*m_app->engine, "Bass"));
		QQuickItem* content = contentItem(dialog);
		QQuickWindow* window = content->window();
		findByType(dialog, "DarkComboBox")->setProperty("currentIndex", 2);
		QTRY_COMPARE(findByType(dialog, "DarkComboBox")->property("currentText").toString(), QString("Macro"));
		QTest::qWait(100);
		window->requestActivate();
		QVERIFY(QTest::qWaitForWindowActive(window));
		QQuickItem* input = findItem(content, [](QQuickItem* i) {
			return QString(i->metaObject()->className()).startsWith("NumericInput") && i->isVisible() && i->isEnabled(); });
		QVERIFY(input);
		click(window, input);
		for (char ch : QByteArray("12")) QTest::keyClick(window, ch);
		QCOMPARE(m_app->sent("/eos/"), QStringList());
		click(window, findByType(dialog, "DarkButton", "Apply"));
		QVERIFY2((bass->getOnMessage() + bass->getOffMessage()).contains("macro/fire=12"), qPrintable(bass->getOnMessage()));
	}

	// Escape closes a window without applying what is entered
	void escapeClosesDialogs()
	{
		noConsoles();
		c().initBeforeQmlIsLoaded();
		m_app->engine->load(QUrl("qrc:/qml/main.qml"));
		c().setOscIpAddress("127.0.0.4");
		for (const char* name : {"EffectSyncDialog", "TapButtonDialog", "SettingsDialog", "AudioInputDialog", "ConsoleDialog", "OscLogDialog", "AboutDialog", "LicensesDialog",
				"PresetsDialog", "BPMOscMessageDialog", "OscMessageDialog", "GetStartedDialog"}) {
			QPointer<QObject> dialog = QByteArray(name) == "OscMessageDialog"
					? open(name, "trigger", triggerColumn(*m_app->engine, "Bass")) : open(name);
			QQuickItem* content = contentItem(dialog);
			QVERIFY2(content, name);
			if (QByteArray(name) == "ConsoleDialog") {
				findItem(content, [](QQuickItem* i) { return i->objectName() == "ipAddress"; })->setProperty("text", "127.0.0.5");
			}
			content->window()->requestActivate();
			QVERIFY(QTest::qWaitForWindowActive(content->window()));
			QTest::keyPress(content->window(), Qt::Key_Escape);  // the window is gone before the release
			QVERIFY2(!TestAccess::dialogs(c()).contains(QString("qrc:/qml/") + name + ".qml"), name);
			QTest::qWait(20);
		}
		QCOMPARE(c().getOscIpAddress(), QString("127.0.0.4"));
	}

	// the handles change the width, and a drag is a single step for undo
	void bandHandles()
	{
		QQuickWindow* window = openMainWindow();
		QVERIFY(window);
		TriggerGuiController& bass = *c().m_bassController;
		bass.setWidth(0.2);
		bass.setMidFreq(120);
		c().m_loMidController->setMidFreq(3000);
		QTest::qWait(800);  // the next change is another step
		QQuickItem* band = findItem(window->contentItem(), [](QQuickItem* i) {
			return QString(i->metaObject()->className()).startsWith("BandpassPreviewInSpectrum"); });
		QVERIFY(band);
		auto child = [&](const QString& name) { return findItem(band, [&](QQuickItem* i) { return i->objectName() == name; }); };
		auto drag = [&](QPoint from, QPoint distance) {
			QTest::mousePress(window, Qt::LeftButton, Qt::NoModifier, from);
			for (int i = 1; i <= 4; ++i) QTest::mouseMove(window, from + distance * i / 4);
			const bool shown = child("bandValues")->isVisible();
			QTest::mouseRelease(window, Qt::LeftButton, Qt::NoModifier, from + distance);
			return shown;
		};
		const double pixel = 1 / band->width();
		const int frequency = bass.getMidFreq();
		QVERIFY(!child("bandValues")->isVisible());
		QVERIFY(drag(centre(child("rightHandle")), {20, 0}));
		QVERIFY2(qAbs(bass.getWidth() - (0.2 + 40 * pixel)) < 3 * pixel, qPrintable(QString::number(bass.getWidth())));
		QVERIFY(!child("bandValues")->isVisible());
		const double wide = bass.getWidth();
		QVERIFY(drag(centre(child("leftHandle")), {10, 0}));
		QVERIFY2(qAbs(bass.getWidth() - (wide - 20 * pixel)) < 3 * pixel, qPrintable(QString::number(bass.getWidth())));
		QCOMPARE(bass.getMidFreq(), frequency);
		QVERIFY(drag(centre(child("leftHandle")), {500, 0}));
		QCOMPARE(bass.getWidth(), 0.05);  // still wide enough to be used
		QCOMPARE(c().getUndoName(), QString("Bass width"));
		c().undo();
		c().undo();
		QCOMPARE(bass.getWidth(), wide);
		c().undo();
		QCOMPARE(bass.getWidth(), 0.2);

		// the threshold sliders as well:
		QQuickItem* slider = findItem(window->contentItem(), [](QQuickItem* i) {
			return QString(i->metaObject()->className()).startsWith("SliderWithIndicator") && i->property("showIndicator").toBool(); });
		const double before = bass.getThreshold();
		drag(slider->mapToScene(QPointF(slider->width() / 2, slider->height() * 0.3)).toPoint(), {0, 30});
		QVERIFY(bass.getThreshold() != before);
		QCOMPARE(c().getUndoName(), QString("Bass threshold"));
		click(window, named(window, "undoButton"));
		QCOMPARE(bass.getThreshold(), before);
		QCOMPARE(slider->property("value").toDouble(), before);
		click(window, named(window, "redoButton"));
		QVERIFY(bass.getThreshold() != before);
		QVERIFY(!c().getCanRedo());
	}

	void links()
	{
		const QString website = "https://www.sound2light.app", repository = "https://github.com/MTLightingDev/Sound2Light";
		m_app->engine->load(QUrl("qrc:/qml/main.qml"));
		auto* window = qobject_cast<QQuickWindow*>(m_app->engine->rootObjects().value(0));
		QVERIFY(window);
		m_urls.clear();
		QDesktopServices::setUrlHandler("https", this, "openUrl");
		for (const char* text : {"Sound2Light Website", "GitHub Repository", "User Guide"}) {
			QObject* item = menuItem(window, text);
			QVERIFY2(item, text);
			QMetaObject::invokeMethod(item, "trigger");
		}
		QObject* about = menuItem(window, "About Sound2Light");
		QVERIFY(about);
		QMetaObject::invokeMethod(about, "trigger");
		QObject* dialog = TestAccess::dialogs(c()).value("qrc:/qml/AboutDialog.qml");
		QVERIFY(dialog);
		// the window has no size without a screen:
		contentItem(dialog)->window()->resize(600, 520);
		contentItem(dialog)->setSize(QSizeF(600, 520));
		QTest::qWait(100);
		for (const char* text : {"www.Sound2Light.app", "GitHub Repository"}) {
			QQuickItem* link = findByType(dialog, "LinkText", text);
			QVERIFY2(link, text);
			QPoint center = link->mapToScene(QPointF(link->width() / 2, link->height() / 2)).toPoint();
			QTest::mouseClick(link->window(), Qt::LeftButton, Qt::NoModifier, center);
		}
		QDesktopServices::unsetUrlHandler("https");
		QCOMPARE(m_urls, QStringList({website, repository, repository + "/blob/master/doc/user-guide.md", website, repository}));
		// nothing is cut off:
		QQuickItem* text = findItem(contentItem(dialog), [](QQuickItem* i) { return i->property("text").toString().startsWith("Turns live audio"); });
		QVERIFY(text);
		for (const char* owner : {"Electronic Theatre Controls", "Proactive LLC"}) QVERIFY(text->property("text").toString().contains(owner));
		QVERIFY(!text->property("text").toString().contains("The Qt Company"));  // in the Licenses window
		QVERIFY2(text->property("contentHeight").toDouble() <= text->height(),
				 qPrintable(QString("%1 > %2").arg(text->property("contentHeight").toDouble()).arg(text->height())));
	}

	// About shows a release without its build, and opens the licenses of the others in a window of their own
	void aboutAndLicenses()
	{
		m_app->engine->load(QUrl("qrc:/qml/main.qml"));
		auto buildLines = [&](const QString& channel) {
			c().setBuildInfo({"1.0.5", channel, "20270101142233", "3f9a1c2"});
			QObject* dialog = open("AboutDialog");
			QQuickItem* version = findByType(dialog, "GreyText", channel == "release" ? "Version 1.0.5" : "Version 1.0.5 beta 2");
			QQuickItem* lines = findItem(contentItem(dialog), [](QQuickItem* i) { return i->objectName() == "buildLines"; });
			const QString result = !version ? QString("no version") : lines->isVisible() ? lines->property("text").toString() : QString();
			c().dialogIsClosed(dialog);
			return result;
		};
		QCOMPARE(buildLines("release"), QString());
		QVERIFY(buildLines("beta.2").contains("\nBuild 20270101142233 "));

		auto licenses = [&] {
			QTest::qWait(100);
			QObject* dialog = TestAccess::dialogs(c()).value("qrc:/qml/LicensesDialog.qml");
			QQuickItem* text = findItem(contentItem(dialog), [](QQuickItem* i) { return i->objectName() == "licenseText"; });
			if (!text) return QStringList();
			QVariant plain;
			QMetaObject::invokeMethod(text, "getText", Q_RETURN_ARG(QVariant, plain), Q_ARG(QVariant, 0), Q_ARG(QVariant, text->property("length")));
			return QStringList({dialog->property("title").toString(), plain.toString()});
		};
		QQuickItem* button = findByType(open("AboutDialog"), "DarkButton", "View Third-Party && Open Source Licenses");
		QVERIFY(button);
		QMetaObject::invokeMethod(button, "clicked");
		const QStringList others = licenses();
		QCOMPARE(others.value(0), QString("Third-Party & Open Source Licenses"));
		QVERIFY(others.value(1).startsWith("Sound2Light includes the software below.") && others.value(1).contains("The Qt Company"));

		// the Help menu has both, one after the other:
		QObject* item = menuItem(qobject_cast<QQuickWindow*>(m_app->engine->rootObjects().value(0)), "Licenses...");
		QVERIFY(item);
		QMetaObject::invokeMethod(item, "trigger");
		const QString all = licenses().value(1);
		QVERIFY(all.startsWith("Sound2Light license") && all.contains("Permission is hereby granted"));
		QVERIFY(all.indexOf("Electronic Theatre Controls") < all.indexOf("Third-party and open source licenses"));
		QVERIFY(all.indexOf("Third-party and open source licenses") < all.indexOf("The Qt Company"));
	}

	// the settings show what is used, and open the dialogs to change it
	void settingsSummary()
	{
		auto* input = new FakeInput(TestAccess::buffer(c()));
		TestAccess::setAudioInput(c(), input);
		c().initBeforeQmlIsLoaded();
		noConsoles();
		m_app->engine->load(QUrl("qrc:/qml/main.qml"));
		c().setUseTcp(false);
		c().setOscIpAddress("127.0.0.4");
		QObject* settings = open("SettingsDialog");
		auto item = [&](const QString& name) {
			return findItem(contentItem(settings), [&](QQuickItem* i) { return i->objectName() == name; }); };
		QQuickItem* inputRow = item("AudioInputDialogRow");
		QQuickItem* consoleRow = item("ConsoleDialogRow");
		QVERIFY(inputRow && consoleRow);
		QCOMPARE(inputRow->property("current").toString(), QString("No audio input"));
		QCOMPARE(consoleRow->property("current").toString(), QString("Eos: UDP, not confirmed"));
		QVERIFY(!item("ipAddress"));

		QMetaObject::invokeMethod(item("AudioInputDialogButton"), "clicked");
		QMetaObject::invokeMethod(item("ConsoleDialogButton"), "clicked");
		QTest::qWait(100);
		QObject* inputs = TestAccess::dialogs(c()).value("qrc:/qml/AudioInputDialog.qml");
		QObject* console = TestAccess::dialogs(c()).value("qrc:/qml/ConsoleDialog.qml");
		QVERIFY(inputs && console);
		QVERIFY(settings->property("visible").toBool());

		// what is chosen there is shown in the settings:
		QQuickItem* fake = findItem(contentItem(inputs), [](QQuickItem* i) {
			return i->property("text").toString() == "Fake" && i->property("checked").isValid(); });
		QVERIFY(fake);
		QVERIFY(!fake->property("checked").toBool());
		QMetaObject::invokeMethod(fake, "clicked");
		QCOMPARE(input->opened, QStringList({"Fake"}));
		QVERIFY(fake->property("checked").toBool());
		QCOMPARE(inputRow->property("current").toString(), QString("Fake"));
		c().setConsoleType("Hog 4");
		QCOMPARE(consoleRow->property("current").toString(), QString("Hog 4: UDP, not confirmed"));
		QMetaObject::invokeMethod(findByType(inputs, "DarkButton", "OK"), "clicked");
		QVERIFY(!inputs->property("visible").toBool());
	}

	// everything fits into the console window
	void consoleDialogLayout()
	{
		c().initBeforeQmlIsLoaded();
		noConsoles();
		m_app->engine->load(QUrl("qrc:/qml/main.qml"));
		c().setOscIpAddress("127.0.0.4");
		QObject* dialog = open("ConsoleDialog");
		QTRY_VERIFY(!TestAccess::consoleFinder(c()).isSearching());
		QQuickItem* content = contentItem(dialog);
		content->window()->resize(380, 640);  // the window has no size without a screen
		content->setSize(QSizeF(380, 640));
		QQuickItem* ok = findByType(dialog, "DarkButton", "OK");
		QQuickItem* list = findItem(content, [](QQuickItem* i) { return i->objectName() == "consoleList"; });
		QVERIFY(ok && list);
		auto check = [&] {
			QTest::qWait(50);
			QVERIFY(ok->mapToItem(content, QPointF(0, ok->height())).y() <= content->height());
			QVERIFY2(list->height() >= 48, qPrintable(QString::number(list->height())));
		};
		for (bool tcp : {true, false}) {
			c().setUseTcp(tcp);
			check();
		}
		c().useConsole("127.0.0.4");  // without an answer, this shows the longest text
		QTRY_VERIFY(!TestAccess::connectionCheck(c()).isRunning());
		check();
	}

	void ipAddress()
	{
		c().initBeforeQmlIsLoaded();
		noConsoles();
		m_app->engine->load(QUrl("qrc:/qml/main.qml"));
		c().setOscIpAddress("10.1.2.3");
		QObject* dialog = open("ConsoleDialog");
		QQuickItem* field = findItem(contentItem(dialog), [](QQuickItem* i) { return i->objectName() == "ipAddress"; });
		QQuickItem* ok = findByType(dialog, "DarkButton", "OK");
		QVERIFY(field && ok);
		QSignalSpy changes(&c(), SIGNAL(addressChanged()));

		// each change interrupts the connection, so there must be only one:
		const QString address = "10.101.1.20";
		for (int i = 1; i <= address.size(); ++i) field->setProperty("text", address.left(i));
		QCOMPARE(changes.size(), 0);
		QMetaObject::invokeMethod(field, "editingFinished");
		QCOMPARE(changes.size(), 1);
		QCOMPARE(c().getOscIpAddress(), address);

		for (const char* invalid : {"", "10.1", "10.1.2.300", "console"}) {
			field->setProperty("text", invalid);
			QMetaObject::invokeMethod(ok, "clicked");
			QVERIFY2(dialog->property("visible").toBool(), invalid);
			QCOMPARE(c().getOscIpAddress(), address);
		}
		field->setProperty("text", " 10.1.2.4 ");
		QMetaObject::invokeMethod(ok, "clicked");
		QCOMPARE(c().getOscIpAddress(), QString("10.1.2.4"));
		QCOMPARE(changes.size(), 2);
	}

	void findConsole()
	{
		// never search the real network in a test:
		TestAccess::consoleFinder(c()).setSearch([](int, std::string& note) {
			note = "Test note";
			eossynckit::FoundConsole a, b;
			a.name = "Booth"; a.ip = "127.0.0.3";
			a.check = eossynckit::AddressCheck::NoAnswer;
			b.name = "Nomad"; b.ip = "127.0.0.2"; b.model = "ETCnomad"; b.version = "3.3.11";
			b.check = eossynckit::AddressCheck::Answers;
			return std::vector<eossynckit::FoundConsole>{a, b};
		});
		c().initBeforeQmlIsLoaded();
		m_app->engine->load(QUrl("qrc:/qml/main.qml"));
		// nothing answers there, and no real console may be contacted:
		TestAccess::connectionCheck(c()).setPorts({}, {}, {});
		c().setOscTcpPort(48003);
		c().setConsoleType("Hog 4");
		QObject* dialog = open("ConsoleDialog");
		QVERIFY(dialog);
		ConsoleFinder& finder = TestAccess::consoleFinder(c());
		// other brands can't be found, so the network is only searched on request:
		QVERIFY(!finder.isSearching());
		QMetaObject::invokeMethod(findByType(dialog, "DarkButton", "Search"), "clicked");
		QVERIFY(finder.isSearching());
		QTRY_VERIFY(!finder.isSearching());
		QCOMPARE(finder.getConsoles().size(), 2);
		QCOMPARE(finder.getNote(), QString("Test note"));
		// only an address that may not work has a warning:
		QCOMPARE(finder.getConsoles()[0].toMap()["warning"].toString(), QString("may not answer"));
		QCOMPARE(finder.getConsoles()[1].toMap()["warning"].toString(), QString());
		QTest::qWait(50);

		QQuickItem* list = findItem(contentItem(dialog), [](QQuickItem* i) { return i->objectName() == "consoleList"; });
		QVERIFY(list);
		QCOMPARE(list->property("count").toInt(), 2);
		// the list creates its buttons when the window is drawn, which can take longer than that on a slow computer:
		QQuickItem* button = nullptr;
		QTRY_VERIFY((button = findItem(list, [](QQuickItem* i) {
			return QString(i->metaObject()->className()).startsWith("DarkButton") && i->y() > 0;
		})));
		auto showsText = [&](const QString& text) {
			return findItem(list, [&](QQuickItem* i) { return i->property("text").toString() == text; }) != nullptr;
		};
		QVERIFY(showsText("127.0.0.3  -  may not answer"));
		QVERIFY(showsText("127.0.0.2  -  ETCnomad  -  3.3.11"));
		QVERIFY(!button->property("highlighted").toBool());
		QMetaObject::invokeMethod(button, "clicked");
		QCOMPARE(c().getOscIpAddress(), QString("127.0.0.2"));
		QCOMPARE(c().getConsoleType(), QString("Eos"));
		QVERIFY(button->property("highlighted").toBool());
		// the fields below follow:
		QQuickItem* field = findItem(contentItem(dialog), [](QQuickItem* i) { return i->objectName() == "ipAddress"; });
		QCOMPARE(field->property("text").toString(), QString("127.0.0.2"));
		QVERIFY(findItem(contentItem(dialog), [](QQuickItem* i) { return i->property("currentText").toString() == "Eos"; }));

		// they also follow the ports that were found, but stay as they are if there are none:
		auto shows = [&](const QString& protocol) {
			return findItem(contentItem(dialog), [&](QQuickItem* i) { return i->property("currentText").toString() == protocol; }) != nullptr;
		};
		QVERIFY(TestAccess::connectionCheck(c()).isRunning());
		QTRY_VERIFY(!TestAccess::connectionCheck(c()).isRunning());
		QVERIFY(!c().getUseTcp());
		QCOMPARE(c().getOscUdpTxPort(), quint16(48001));
		QVERIFY(shows("UDP"));
		c().useConnection({{"useTcp", true}, {"osc_1_1", true}, {"tcpPort", 48004}});
		QVERIFY(c().getUseTcp() && c().getUseOsc_1_1());
		QCOMPARE(c().getOscTcpPort(), quint16(48004));
		QVERIFY(shows("TCP 1.1"));
	}

	// a crash must not lose more than the last seconds
	void autosaveAfterChange()
	{
		auto* input = new FakeInput(TestAccess::buffer(c()));
		input->works = true;
		TestAccess::setAudioInput(c(), input);
		c().initBeforeQmlIsLoaded();
		m_app->engine->load(QUrl("qrc:/qml/main.qml"));
		c().initAfterQmlIsLoaded();
		QTest::qWait(100);
		c().setOscUdpTxPort(48002);
		QVERIFY(QSettings().value("oscTxPort").toInt() != 48002);
		QTRY_COMPARE_WITH_TIMEOUT(QSettings().value("oscTxPort").toInt(), 48002, 6000);
		// changes of a trigger as well:
		QVERIFY(!TestAccess::autosaveIsScheduled(c()));
		c().m_bassController->setThreshold(0.3);
		QVERIFY(TestAccess::autosaveIsScheduled(c()));
		QSettings().clear();
	}

	void openWithoutError_data()
	{
		QTest::addColumn<QString>("name");
		for (const char* name : {"EffectSyncDialog", "TapButtonDialog", "SettingsDialog", "AudioInputDialog", "ConsoleDialog", "OscLogDialog", "AboutDialog", "LicensesDialog", "PresetsDialog",
				"BPMOscMessageDialog", "OscMessageDialog", "GetStartedDialog"}) QTest::newRow(name) << name;
	}

	void openWithoutError()
	{
		QFETCH(QString, name);
		noConsoles();
		m_app->engine->load(QUrl("qrc:/qml/main.qml"));
		QObject* dialog = name == "OscMessageDialog"
				? open(name, "trigger", triggerColumn(*m_app->engine, "Bass")) : open(name);
		QVERIFY2(m_messages.isEmpty(), qPrintable(m_messages.join("|")));
		QVERIFY(dialog);
		QVERIFY(dialog->property("visible").toBool());
	}

	void chooseTarget()
	{
		m_app->engine->load(QUrl("qrc:/qml/main.qml"));
		c().setConsoleType("Eos");
		auto* bass = c().m_bassController;
		QObject* dialog = open("OscMessageDialog", "trigger", triggerColumn(*m_app->engine, "Bass"));
		QQuickItem* box = findByType(dialog, "DarkComboBox");
		QVERIFY(box);
		QCOMPARE(box->property("currentText").toString(), QString("--- Inactive"));
		box->setProperty("currentIndex", 2);
		QTRY_COMPARE(box->property("currentText").toString(), QString("Macro"));
		QMetaObject::invokeMethod(findByType(dialog, "DarkButton", "Apply"), "clicked");
		QTRY_VERIFY(bass->getOnMessage().contains("macro/fire="));
	}

	// the window opens beside its trigger, and doesn't cover what the triggers send
	void messageWindowPosition()
	{
		QQuickWindow* window = openMainWindow();
		QVERIFY(window);
		window->setPosition(0, 0);
		window->resize(780, 560);  // the offscreen screen is only 800 x 800
		QTest::qWait(100);
		auto column = [&](const QString& name) { return qobject_cast<QQuickItem*>(triggerColumn(*m_app->engine, name).value<QObject*>()); };
		QQuickWindow* dialog = qobject_cast<QQuickWindow*>(open("OscMessageDialog", "trigger", triggerColumn(*m_app->engine, "Bass")));
		QVERIFY(dialog);
		QCOMPARE(dialog->transientParent(), window);
		QCOMPARE(dialog->modality(), Qt::NonModal);  // the main window can be used
		auto rect = [&](QQuickItem* i) { return QRect(window->mapToGlobal(i->mapToScene(QPointF(0, 0)).toPoint()), QSize(int(i->width()), int(i->height()))); };
		for (const char* name : {"Bass", "LoMid", "HiMid", "High", "Level", "Silence"}) {
			open("OscMessageDialog", "trigger", triggerColumn(*m_app->engine, name));
			QCOMPARE(dialog->property("trigger").value<QObject*>(), column(name));
			auto* sends = column(name)->property("sendsItem").value<QQuickItem*>();
			// (there is no space beside the column in the middle of such a small screen)
			const QRect own = rect(column(name)), screen = window->screen()->availableGeometry();
			if (own.left() - screen.left() >= 408 || screen.right() - own.right() >= 408) QVERIFY2(!dialog->geometry().intersects(own), name);
			QVERIFY2(dialog->geometry().bottom() < rect(sends).top(), name);
			QVERIFY2(window->screen()->availableGeometry().contains(dialog->geometry()), name);
		}
		// it stays where the user moved it:
		dialog->setPosition(20, 50);
		open("OscMessageDialog", "trigger", triggerColumn(*m_app->engine, "Bass"));
		QCOMPARE(dialog->position(), QPoint(20, 50));
	}

	// The window stays open, and changes are only lost if the user says so
	void messageWindowStaysOpen()
	{
		QQuickWindow* window = openMainWindow();
		QVERIFY(window);
		auto* bass = c().m_bassController;
		auto* loMid = c().m_loMidController;
		bass->setOscMessages("/eos/user/<USER>/macro/fire=3", "", "", 0, 1, "Macro 3");
		loMid->setOscMessages("/eos/user/<USER>/macro/fire=4", "", "", 0, 1, "Macro 4");
		const QString url = "qrc:/qml/OscMessageDialog.qml";
		auto sendsOf = [&](const QString& name) { return triggerColumn(*m_app->engine, name).value<QObject*>()->property("sendsItem").value<QQuickItem*>(); };
		click(window, sendsOf("Bass"));
		QTRY_VERIFY(TestAccess::dialogs(c()).contains(url));
		QPointer<QQuickWindow> dialog = qobject_cast<QQuickWindow*>(TestAccess::dialogs(c()).value(url));
		QVERIFY(dialog);
		QTest::qWait(100);
		auto shown = [&] { return dialog->property("trigger").value<QObject*>()->property("triggerName").toString(); };
		auto question = [&] { return findItem(dialog->contentItem(), [](QQuickItem* i) { return i->objectName() == "question"; }); };
		auto press = [&](const QString& text) {
			QQuickItem* button = findItem(dialog->contentItem(), [&](QQuickItem* i) {
				return QString(i->metaObject()->className()).startsWith("DarkButton") && i->isVisible() && i->property("text").toString() == text; });
			if (!button) qFatal("button %s not found", qPrintable(text));
			click(dialog, button);
		};
		auto macro = [&] { return findItem(dialog->contentItem(), [](QQuickItem* i) {
			return QString(i->metaObject()->className()).startsWith("NumericInput") && i->isVisible() && i->isEnabled(); }); };
		auto type = [&](const char* text) {
			QTest::qWait(QApplication::doubleClickInterval() + 50);
			click(dialog, macro());
			for (const char* ch = text; *ch; ++ch) QTest::keyClick(dialog, *ch);
		};
		QCOMPARE(shown(), QString("Bass"));
		QCOMPARE(dialog->title(), QString("Bass sends"));

		// nothing is applied while typing, and the window stays open after applying:
		type("12");
		QVERIFY(bass->getOnMessage().endsWith("=3"));
		press("Apply");
		QVERIFY(bass->getOnMessage().endsWith("=12"));
		QVERIFY(dialog && dialog->isVisible() && !dialog->property("changed").toBool());

		// without changes it switches at once:
		click(window, sendsOf("LoMid"));
		QCOMPARE(shown(), QString("LoMid"));
		QCOMPARE(macro()->property("value").toInt(), 4);
		QVERIFY(!question()->isVisible());

		// otherwise it asks, even if the number was not finished with Enter:
		type("55");
		click(window, sendsOf("Bass"));
		QVERIFY(question()->isVisible());
		QCOMPARE(shown(), QString("LoMid"));
		press("Keep editing");
		QVERIFY(!question()->isVisible() && dialog->property("changed").toBool());
		QCOMPARE(macro()->property("value").toInt(), 55);
		click(window, sendsOf("Bass"));
		QTest::keyClick(dialog, Qt::Key_Escape);  // like Keep editing
		QVERIFY(!question()->isVisible() && dialog && dialog->property("changed").toBool());
		click(window, sendsOf("Bass"));
		press("Discard");
		QCOMPARE(shown(), QString("Bass"));
		QCOMPARE(macro()->property("value").toInt(), 12);
		QVERIFY(loMid->getOnMessage().endsWith("=4"));

		type("13");
		click(window, sendsOf("LoMid"));
		press("Apply");
		QCOMPARE(shown(), QString("LoMid"));
		QVERIFY(bass->getOnMessage().endsWith("=13"));
		QVERIFY(loMid->getOnMessage().endsWith("=4"));

		// it follows changes from outside, i.e. undo or another preset, but not while something is entered:
		loMid->setOscMessages("/eos/user/<USER>/macro/fire=7", "", "", 0, 1, "Macro 7");
		QCOMPARE(macro()->property("value").toInt(), 7);
		c().undo();
		QCOMPARE(macro()->property("value").toInt(), 4);
		type("9");
		QTest::keyClick(dialog, Qt::Key_Return);
		loMid->setOscMessages("/eos/user/<USER>/macro/fire=8", "", "", 0, 1, "Macro 8");
		QCOMPARE(macro()->property("value").toInt(), 9);

		// closing asks as well:
		press("Close");
		QVERIFY(question()->isVisible());
		press("Keep editing");
		dialog->close();  // like the button in the title bar
		QVERIFY(dialog && dialog->isVisible() && question()->isVisible());
		press("Discard");
		QTRY_VERIFY(!dialog);
		QVERIFY(loMid->getOnMessage().endsWith("=8"));
		QVERIFY(!TestAccess::dialogs(c()).contains(url));

		// and it can be opened again, for another console:
		c().setConsoleType("Hog 4");
		click(window, sendsOf("LoMid"));
		QTRY_VERIFY(TestAccess::dialogs(c()).contains(url));
		dialog = qobject_cast<QQuickWindow*>(TestAccess::dialogs(c()).value(url));
		QTRY_COMPARE(findByType(dialog, "DarkComboBox")->property("currentText").toString(), QString("Custom"));
		c().setConsoleType("Eos");
		QTRY_COMPARE(findByType(dialog, "DarkComboBox")->property("currentText").toString(), QString("Macro"));
		dialog->close();
		QTRY_VERIFY(!dialog);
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

	// the OSC dialog must show existing messages correctly, and must not change them when applying
	void messagesAreKept()
	{
		m_app->engine->load(QUrl("qrc:/qml/main.qml"));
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

#include "DiagnosticLog.h"

#include <QDebug>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QStandardPaths>
#include <QTemporaryDir>
#include <QtTest>
#include <thread>
#include <vector>

class TestDiagnostics : public QObject
{
	Q_OBJECT

private slots:
	void initTestCase()
	{
		QStandardPaths::setTestModeEnabled(true);  // don't touch the real log
		QCoreApplication::setOrganizationName("DiagnosticLogTest");
		QCoreApplication::setApplicationName("DiagnosticLogTest");
		QDir(DiagnosticLog::directory()).removeRecursively();
		QVERIFY(DiagnosticLog::install("1.2.3"));
	}

	void redact_data()
	{
		QTest::addColumn<QString>("input");
		QTest::addColumn<QString>("expected");
		QTest::newRow("ipv4") << "to 192.168.1.50." << "to <ip>.";
		QTest::newRow("ipv4 port") << "10.0.0.5:3032" << "<ip>:3032";
		QTest::newRow("localhost") << "127.0.0.1" << "127.0.0.1";
		QTest::newRow("version") << "version 1.0.0" << "version 1.0.0";
		QTest::newRow("long version") << "0.0.3.1.0.2" << "0.0.3.1.0.2";
		QTest::newRow("ipv6") << "at fe80::1ff:fe23:4567:890a%en0 ok" << "at <ip> ok";
		QTest::newRow("full ipv6") << "2001:db8:0:0:1:2:3:4" << "<ip>";
		QTest::newRow("mac") << "00:1b:63:84:45:e6" << "<ip>";
		QTest::newRow("time") << "10:20:30" << "10:20:30";
		QTest::newRow("c++ name") << "MainController::save" << "MainController::save";
		QTest::newRow("email") << "mail anna.b@example.org now" << "mail <email> now";
		QTest::newRow("home") << QDir::homePath() + "/show.s2l" << "~/show.s2l";
		// as written by qDebug() on Windows, with doubled backslashes:
		QTest::newRow("home quoted") << QDir::toNativeSeparators(QDir::homePath()).replace("\\", "\\\\") + "!" << "~!";
		QTest::newRow("osc") << "/eos/user/1/sub/1/fire=1.0" << "/eos/user/1/sub/1/fire=1.0";
	}
	void redact()
	{
		QFETCH(QString, input);
		QFETCH(QString, expected);
		QCOMPARE(DiagnosticLog::redact(input), expected);
	}

	void savesReport()
	{
		qWarning() << "Lost connection to 192.168.1.50";
		QVariantMap state;
		state["Protocol"] = "TCP 1.1";
		state["Address"] = "192.168.1.51";
		QTemporaryDir dir;
		const QString name = dir.filePath("report.txt");
		QVERIFY(DiagnosticLog::saveReport(name, state));
		QFile file(name);
		QVERIFY(file.open(QIODevice::ReadOnly));
		const QString text = QString::fromUtf8(file.readAll());
		QVERIFY(text.contains("Version: 1.2.3"));
		QVERIFY(text.contains("Protocol: TCP 1.1"));
		QVERIFY(text.contains("Lost connection to <ip>"));
		QVERIFY(!text.contains("192.168"));
	}

	void collapsesRepeats()
	{
		for (int i = 0; i < 50; ++i) qWarning("Connection refused");
		const QString text = DiagnosticLog::report();
		QCOMPARE(text.count("Connection refused"), 1);
		QVERIFY(text.contains("(last message repeated 49 times)"));
	}

	void reportsErrors()
	{
		QString error;
		QVERIFY(!DiagnosticLog::saveReport("/does/not/exist/report.txt", QVariantMap(), &error));
		QVERIFY(!error.isEmpty());
	}

	// several threads at once, and more text than the files may hold
	void rotates()
	{
		QtMessageHandler toFile = qInstallMessageHandler(nullptr);
		const QString text(1000, 'x');
		std::vector<std::thread> threads;
		for (int t = 0; t < 4; ++t) {
			threads.emplace_back([&, t] {
				QMessageLogContext context;
				for (int i = 0; i < 1500; ++i) toFile(QtDebugMsg, context, QString("%1 %2 ").arg(t).arg(i) + text);
			});
		}
		for (auto& thread : threads) thread.join();
		qInstallMessageHandler(toFile);

		const QFileInfoList files = QDir(DiagnosticLog::directory()).entryInfoList({"*.log"}, QDir::Files);
		QCOMPARE(files.size(), 3);
		for (const QFileInfo& file : files) QVERIFY(file.size() < 1024 * 1024 + 2000);
	}
};

QTEST_GUILESS_MAIN(TestDiagnostics)
#include "tst_diagnostics.moc"

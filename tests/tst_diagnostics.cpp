#include "AboutInfo.h"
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
		QVERIFY(DiagnosticLog::install("1.2.3-beta.2+20270101142233.3f9a1c2"));
	}

	// with the full version, because About only shows a part of it
	void startsWithVersion()
	{
		const QString log = DiagnosticLog::report().section("--- Log, times in UTC ---\n", 1);
		QVERIFY2(log.section('\n', 0, 0).contains("INFO  Started 1.2.3-beta.2+20270101142233.3f9a1c2 on "), qPrintable(log));
	}

	void aboutVersion_data()
	{
		QTest::addColumn<QString>("channel");
		QTest::addColumn<QString>("source");
		QTest::addColumn<QString>("version");
		QTest::addColumn<QString>("build");
		const QString built = "Built January 1, 2027 at 7:22 AM\nBuild 20270101142233 \u00b7 3f9a1c2";
		QTest::newRow("release") << "release" << "3f9a1c2" << "Version 1.0.5" << "";
		QTest::newRow("beta") << "beta.2" << "3f9a1c2" << "Version 1.0.5 beta 2" << built;
		QTest::newRow("dev") << "dev" << "3f9a1c2" << "Version 1.0.5 dev" << built;
		QTest::newRow("modified") << "dev" << "3f9a1c2.modified-3838a9a7" << "Version 1.0.5 dev" << built + ", modified 3838a9a7";
	}
	void aboutVersion()
	{
		QFETCH(QString, channel);
		QFETCH(QString, source);
		QFETCH(QString, version);
		QFETCH(QString, build);
		const BuildInfo info{"1.0.5", channel, "20270101142233", source};
		QCOMPARE(AboutInfo::versionLine(info), version);
		QCOMPARE(AboutInfo::buildLines(info, QTimeZone(-7 * 3600)), build);
	}

	// a build without number, made with qmake
	void aboutWithoutNumber() { QCOMPARE(AboutInfo::buildLines({"1.0.5", "dev", "", ""}), QString()); }

	void licenses()
	{
		const QString own = AboutInfo::ownLicense(), others = AboutInfo::thirdPartyLicenses();
		for (const char* text : {"2016 Electronic Theatre Controls", "2025 Proactive LLC", "Permission is hereby granted"}) QVERIFY2(own.contains(text), text);
		QVERIFY(!own.contains("//  ") && !own.contains("Qt"));
		QVERIFY(others.contains("Sound2Light includes the software below. Each part belongs to its own authors and has its own license."));
		for (const char* text : {"<h3>Qt 5.15</h3>", "<h3>FFTReal</h3>", "<h3>EosSyncKit 1.0.0 (console search only)</h3>", "The Qt Company",
				"<h3>LGPL-3.0.txt</h3>", "<h3>GPL-3.0.txt</h3>", "GNU LESSER GENERAL PUBLIC LICENSE"}) QVERIFY2(others.contains(text), text);
		QVERIFY(!others.contains("Electronic Theatre Controls"));
		#ifdef Q_OS_MACOS
		QVERIFY(others.contains("<h3>PCRE2</h3>") && others.contains("<h3>PCRE2.txt</h3>"));
		#endif
	}

	void redact_data()
	{
		QTest::addColumn<QString>("input");
		QTest::addColumn<QString>("expected");
		QTest::newRow("ipv4") << "to 192.168.1.50." << "to <ip>.";
		QTest::newRow("ipv4 port") << "10.0.0.5:3032" << "<ip>:3032";
		QTest::newRow("localhost") << "127.0.0.1" << "127.0.0.1";
		QTest::newRow("version") << "version 1.0.0" << "version 1.0.0";
		QTest::newRow("full version") << "1.0.5-beta.2+20270101142233.9436649" << "1.0.5-beta.2+20270101142233.9436649";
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
		QVERIFY(text.contains("Version: 1.2.3-beta.2+"));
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

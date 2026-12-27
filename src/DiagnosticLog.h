#ifndef DIAGNOSTICLOG_H
#define DIAGNOSTICLOG_H

#include <QString>
#include <QVariantMap>

// Writes the messages of qDebug(), qWarning() etc. to a small log file on this computer, and creates a
// report that users can attach to an issue. Nothing is ever sent.
//
// Addresses, email addresses and the home folder are masked before anything is written.
// Needs only Qt Core, works with Qt 5.15 and Qt 6.
namespace DiagnosticLog {

	// Starts the log. Call it once in main(), after the QCoreApplication was created and the organization
	// and application names were set. It stops by itself when the application object is destroyed.
	// Returns false if the file can't be used, for example because another copy of the app is running.
	bool install(const QString& appVersion);

	// folder of the log files
	QString directory();

	// masks addresses, email addresses and the home folder
	QString redact(QString text);

	// the text of the report: system, the given values, and the log
	QString report(const QVariantMap& state = QVariantMap());

	// writes the report to a file
	bool saveReport(const QString& fileName, const QVariantMap& state = QVariantMap(), QString* error = nullptr);
}

#endif // DIAGNOSTICLOG_H

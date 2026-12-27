#include "DiagnosticLog.h"

#include <QCoreApplication>
#include <QDateTime>
#include <QDir>
#include <QFile>
#include <QLockFile>
#include <QMutex>
#include <QMutexLocker>
#include <QRegularExpression>
#include <QSaveFile>
#include <QStandardPaths>
#include <QSysInfo>

namespace {

const qint64 MAX_FILE_SIZE = 1024 * 1024;
const int MAX_FILES = 3;  // the current file and two older ones

struct State {
	QMutex mutex;
	QFile file;
	QLockFile* lock = nullptr;
	QString version;
	QtMessageHandler previousHandler = nullptr;
	bool installed = false;
	bool lastRunCrashed = false;
	QString lastLevel, lastMessage;
	int repeats = 0;
};

// never deleted, because other threads can still log while the program ends
State& state()
{
	static State* s = new State;
	return *s;
}

QString logPath(int index)
{
	return DiagnosticLog::directory() + (index == 0 ? QString("/app.log") : QString("/app.%1.log").arg(index));
}

// the mutex has to be locked
void openAndRotate(State& s)
{
	if (s.file.isOpen() && s.file.size() < MAX_FILE_SIZE) return;
	if (!s.file.isOpen()) {
		s.file.setFileName(logPath(0));
		if (s.file.size() < MAX_FILE_SIZE) {
			s.file.open(QIODevice::WriteOnly | QIODevice::Append);
			return;
		}
	}
	s.file.close();
	QFile::remove(logPath(MAX_FILES - 1));
	for (int i = MAX_FILES - 2; i >= 0; --i) {
		QFile::rename(logPath(i), logPath(i + 1));
	}
	// Truncate: if renaming failed, the file must not grow without limit
	s.file.open(QIODevice::WriteOnly | QIODevice::Truncate);
}

// the mutex has to be locked
void writeLine(State& s, const QString& level, const QString& text)
{
	openAndRotate(s);
	if (!s.file.isOpen()) return;
	const QString line = QDateTime::currentDateTimeUtc().toString(Qt::ISODateWithMs) + " " + level + " "
		+ DiagnosticLog::redact(text) + "\n";
	s.file.write(line.toUtf8());
	s.file.flush();  // so that the last lines before a crash are not lost
}

// the mutex has to be locked
void writeRepeats(State& s)
{
	if (s.repeats > 0) writeLine(s, s.lastLevel, QString("(last message repeated %1 times)").arg(s.repeats));
	s.repeats = 0;
}

// Collapses repeated messages, for example of a connection that is tried again every few seconds.
// Otherwise they would push everything else out of the log. The mutex has to be locked.
void writeMessage(State& s, const QString& level, const QString& message)
{
	if (level == s.lastLevel && message == s.lastMessage) {
		if (++s.repeats >= 100) writeRepeats(s);
		return;
	}
	writeRepeats(s);
	s.lastLevel = level;
	s.lastMessage = message;
	writeLine(s, level, message);
}

void handler(QtMsgType type, const QMessageLogContext& context, const QString& message)
{
	State& s = state();
	// Qt could log a message itself while the file is written
	static thread_local bool busy = false;
	if (!busy) {
		busy = true;
		QString level;
		switch (type) {
			case QtDebugMsg: level = "DEBUG"; break;
			case QtInfoMsg: level = "INFO "; break;
			case QtWarningMsg: level = "WARN "; break;
			case QtCriticalMsg: level = "ERROR"; break;
			case QtFatalMsg: level = "FATAL"; break;
		}
		const QString category = context.category && qstrcmp(context.category, "default") != 0
			? QString::fromUtf8(context.category) + ": " : QString();
		{
			QMutexLocker locker(&s.mutex);
			if (s.installed) writeMessage(s, level, category + message);
		}
		busy = false;
	}
	// still show it in the terminal or debugger
	if (s.previousHandler) s.previousHandler(type, context, message);
}

void uninstall()
{
	State& s = state();
	qInstallMessageHandler(s.previousHandler);
	QMutexLocker locker(&s.mutex);
	if (!s.installed) return;
	writeRepeats(s);
	writeLine(s, "INFO ", "Closed normally");
	s.installed = false;
	s.file.close();
	delete s.lock;  // removes the lock file. It stays if the app crashes.
	s.lock = nullptr;
}

}  // namespace


QString DiagnosticLog::directory()
{
	return QStandardPaths::writableLocation(QStandardPaths::AppLocalDataLocation) + "/logs";
}

bool DiagnosticLog::install(const QString& appVersion)
{
	State& s = state();
	{
		QMutexLocker locker(&s.mutex);
		if (s.installed) return true;
		s.version = appVersion;
		if (!QDir().mkpath(directory())) return false;

		// The lock file is removed at a normal exit. So if it exists but its process doesn't, the app crashed,
		// was killed, or the computer was switched off.
		const QString lockPath = directory() + "/app.lock";
		const bool lockExisted = QFile::exists(lockPath);
		s.lock = new QLockFile(lockPath);
		s.lock->setStaleLockTime(0);  // only stale if the process is gone, not because of its age
		if (!s.lock->tryLock(0)) {
			delete s.lock;
			s.lock = nullptr;
			return false;
		}
		s.lastRunCrashed = lockExisted;

		openAndRotate(s);
		if (!s.file.isOpen()) {
			delete s.lock;
			s.lock = nullptr;
			return false;
		}
		s.installed = true;
		if (s.lastRunCrashed) writeLine(s, "WARN ", "The previous run did not close normally");
		writeLine(s, "INFO ", QString("Started version %1 on %2").arg(appVersion, QSysInfo::prettyProductName()));
	}
	s.previousHandler = qInstallMessageHandler(handler);
	qAddPostRoutine(uninstall);
	return true;
}

QString DiagnosticLog::redact(QString text)
{
	// home folder, also in the form with backslashes
	const QString home = QDir::homePath();
	if (home.size() > 1) {
		text.replace(home, "~", Qt::CaseInsensitive);
		text.replace(QDir::toNativeSeparators(home), "~", Qt::CaseInsensitive);
		// qDebug() doubles the backslashes of a QString:
		text.replace(QDir::toNativeSeparators(home).replace("\\", "\\\\"), "~", Qt::CaseInsensitive);
	}

	static const QRegularExpression email("[A-Za-z0-9._%+-]+@[A-Za-z0-9-]+(?:\\.[A-Za-z0-9-]+)+");
	text.replace(email, "<email>");

	// IPv4. Addresses of this computer (127.x) are kept, they help to find mistakes in the settings.
	static const QRegularExpression ipv4("(?<![\\d.])(?!127\\.)\\d{1,3}(?:\\.\\d{1,3}){3}(?!\\.?\\d)");
	text.replace(ipv4, "<ip>");

	// IPv6 and MAC addresses. A time like 10:20:30 looks similar, so the colons are counted.
	static const QRegularExpression colons("(?<![\\w:])(?:[0-9A-Fa-f]{0,4}:){2,7}[0-9A-Fa-f]{0,4}(?![\\w:])(?:%\\w+)?");
	int position = 0;
	QRegularExpressionMatch match;
	while ((match = colons.match(text, position)).hasMatch()) {
		const QString found = match.captured();
		const int count = found.count(':');
		const bool isAddress = (found.contains("::") && found.size() > 2 && found != "::1") || count == 7 || count == 5;
		const QString replacement = isAddress ? QString("<ip>") : found;
		text.replace(match.capturedStart(), match.capturedLength(), replacement);
		position = int(match.capturedStart()) + qMax(1, int(replacement.size()));
	}
	return text;
}

QString DiagnosticLog::report(const QVariantMap& values)
{
	State& s = state();
	QMutexLocker locker(&s.mutex);
	if (s.installed) writeRepeats(s);

	QString text;
	text += QCoreApplication::applicationName() + " diagnostic report\n";
	text += "Please read this before you share it. Addresses and your home folder were masked automatically.\n\n";
	text += "Version: " + s.version + "\n";
	text += "Created: " + QDateTime::currentDateTimeUtc().toString(Qt::ISODate) + "\n";
	text += "System: " + QSysInfo::prettyProductName() + " (" + QSysInfo::kernelType() + " " + QSysInfo::kernelVersion() + ")\n";
	text += "Processor: " + QSysInfo::currentCpuArchitecture() + ", app built for " + QSysInfo::buildCpuArchitecture() + "\n";
	text += QString("Qt: ") + qVersion() + "\n";
	text += QString("Previous run: ") + (!s.installed ? "unknown, the log is not active"
		: s.lastRunCrashed ? "did not close normally" : "closed normally, or this is the first run") + "\n";

	if (!values.isEmpty()) {
		text += "\n--- State ---\n";
		for (auto it = values.constBegin(); it != values.constEnd(); ++it) {
			text += it.key() + ": " + redact(it.value().toString()) + "\n";
		}
	}

	text += "\n--- Log, times in UTC ---\n";
	for (int i = MAX_FILES - 1; i >= 0; --i) {
		QFile file(logPath(i));
		if (file.open(QIODevice::ReadOnly)) text += QString::fromUtf8(file.readAll());
	}
	return text;
}

bool DiagnosticLog::saveReport(const QString& fileName, const QVariantMap& values, QString* error)
{
	const QByteArray data = report(values).toUtf8();
	QSaveFile file(fileName);
	if (file.open(QIODevice::WriteOnly) && file.write(data) == data.size() && file.commit()) return true;
	if (error) *error = file.errorString();
	return false;
}

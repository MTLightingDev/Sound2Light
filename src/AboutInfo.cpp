// Copyright (c) 2027 Proactive LLC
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

#include "AboutInfo.h"

#include <QDateTime>
#include <QDir>
#include <QFile>
#include <QLocale>
#include <QRegularExpression>

namespace {

QString readText(const QString& fileName)
{
	QFile file(fileName);
	if (!file.open(QIODevice::ReadOnly)) return QString();
	return QString::fromUtf8(file.readAll()).remove('\r').trimmed();
}

QString paragraph(const QString& text)
{
	return "<p style=\"white-space: pre-wrap\">" + text.toHtmlEscaped() + "</p>";
}

// Blocks with indented lines are about one library, and start with its name
QString noticesToHtml(const QString& notices)
{
	QString html;
	for (const QString& block : notices.split("\n\n")) {
		const int end = block.indexOf("\n  ");
		if (end < 0) {
			html += paragraph(block);
		} else {
			html += "<h3>" + block.left(end).toHtmlEscaped() + "</h3>" + paragraph(block.mid(end + 3).replace("\n  ", "\n"));
		}
	}
	return html;
}

}  // namespace


QString AboutInfo::versionLine(const BuildInfo& build)
{
	QString line = "Version " + build.version;
	if (build.channel != "release") line += " " + QString(build.channel).replace('.', ' ');
	return line;
}

QString AboutInfo::buildLines(const BuildInfo& build, const QTimeZone& zone)
{
	if (build.channel == "release" || build.number.isEmpty()) return QString();
	QString lines;
	QDateTime time = QDateTime::fromString(build.number, "yyyyMMddHHmmss");
	if (time.isValid()) {
		time.setTimeSpec(Qt::UTC);
		lines = "Built " + QLocale(QLocale::English).toString(time.toTimeZone(zone), "MMMM d, yyyy 'at' h:mm AP") + "\n";
	}
	return lines + "Build " + build.number + QString::fromUtf8(" \u00b7 ") + QString(build.source).replace(".modified-", ", modified ");
}

QString AboutInfo::ownCopyright()
{
	return QString::fromUtf8("Copyright \u00a9 2016 Electronic Theatre Controls, Inc. (original software)\n"
		"Copyright \u00a9 2025 Proactive LLC, Billings, Montana, USA (changes)\n"
		"Developed by MTLightingDev. Available under the MIT License.");
}

QString AboutInfo::ownLicense()
{
	// the file has the form of a comment in the source code
	QString license = readText(":/licenses/LICENSE.txt");
	license.remove(QRegularExpression("^// ?", QRegularExpression::MultilineOption));
	return paragraph(ownCopyright()) + paragraph(license);
}

QString AboutInfo::thirdPartyLicenses()
{
	QString notices, texts;
	for (const char* folder : {":/licenses/all", ":/licenses/macos"}) {  // the second one only exists on a Mac
		for (const QFileInfo& file : QDir(folder).entryInfoList(QDir::Files, QDir::Name)) {
			const QString text = readText(file.filePath());
			if (file.fileName().startsWith("THIRD-PARTY-NOTICES")) {
				notices += noticesToHtml(text);
			} else {
				texts += "<h3>" + file.fileName().toHtmlEscaped() + "</h3>" + paragraph(text);
			}
		}
	}
	return notices + "<h2>License texts</h2>" + texts;
}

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

#ifndef ABOUTINFO_H
#define ABOUTINFO_H

#include <QString>
#include <QTimeZone>

// Which build this is. The values come from BuildStamp.h, which cmake/BuildStamp.cmake makes at every build of changed code.
struct BuildInfo
{
	QString version;  // "1.0.5"
	QString channel;  // "dev", "alpha.1", "beta.2" or "release"
	QString number;  // time of the build in UTC, "20270101142233"
	QString source;  // commit, "3f9a1c2" or "3f9a1c2.modified-3838a9a7"
};

// The texts of the About and Licenses windows
namespace AboutInfo
{
	// "Version 1.0.5" for a release, "Version 1.0.5 beta 2" otherwise
	QString versionLine(const BuildInfo& build);

	// when the app was built, in the given time zone, and from what. Empty for a release.
	QString buildLines(const BuildInfo& build, const QTimeZone& zone = QTimeZone::systemTimeZone());

	// the copyright of Sound2Light itself. The MIT license requires the line of ETC to stay.
	QString ownCopyright();

	// HTML: the license of Sound2Light itself
	QString ownLicense();

	// HTML: the notices and license texts of the included software, from the files in packaging/
	QString thirdPartyLicenses();
}

#endif // ABOUTINFO_H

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

#ifndef PLOTITEM_H
#define PLOTITEM_H

#include <QColor>
#include <QImage>
#include <QQuickItem>
#include <QSGGeometry>
#include <QVector>

class MainController;

// Draws the spectrum or the waveform.
//
// The graphs are handed to the graphics card as triangles. A QML Canvas would paint them with the CPU, copy the
// picture to the graphics card and draw the whole window twice for each update, which was most of the load of the app.
// Without graphics acceleration ("software" backend of Qt Quick) triangles are not available, so a picture is used.
class PlotItem : public QQuickItem
{
	Q_OBJECT
	Q_PROPERTY(Type type MEMBER m_type)
	Q_PROPERTY(QObject* source READ getSource WRITE setSource)

public:
	enum Type { Spectrum, Waveform };
	Q_ENUM(Type)

	explicit PlotItem(QQuickItem* parent = nullptr);

	QObject* getSource() const;
	void setSource(QObject* value);

	// makes the item available in QML
	static void registerType();

	using Vertices = QVector<QSGGeometry::ColoredPoint2D>;

	// returns the triangles of the graph, three points each
	Vertices createVertices() const;
	// paints the same graph with the CPU
	QImage createImage(qreal devicePixelRatio) const;

public slots:
	// draws the current data, does nothing while the item is hidden
	void refresh();

protected:
	QSGNode* updatePaintNode(QSGNode* oldNode, UpdatePaintNodeData*) override;

private:
	// one column of the waveform
	struct Column { float height; bool isOnset; QColor color; };
	QVector<Column> getColumns(int& capacity) const;
	QVector<QPointF> getSpectrumOutline() const;

	Type m_type = Spectrum;
	MainController* m_controller = nullptr;
};

#endif // PLOTITEM_H

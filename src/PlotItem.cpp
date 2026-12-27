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

#include "PlotItem.h"

#include "MainController.h"

#include <QLineF>
#include <QPainter>
#include <QPainterPath>
#include <QQuickWindow>
#include <QSGGeometryNode>
#include <QSGImageNode>
#include <QSGRendererInterface>
#include <QSGVertexColorMaterial>

#include <algorithm>

static const QColor BACKGROUND(0x27, 0x27, 0x27);
static const QColor SPECTRUM_TOP(0xB5, 0xB7, 0xBA);
static const QColor SPECTRUM_BOTTOM(0x55, 0x55, 0x55);

static QSGGeometry::ColoredPoint2D vertex(const QPointF& point, const QColor& color, int alpha = 255)
{
	// the color has to be multiplied by the alpha value
	QSGGeometry::ColoredPoint2D result;
	result.set(float(point.x()), float(point.y()), uchar(color.red() * alpha / 255),
			   uchar(color.green() * alpha / 255), uchar(color.blue() * alpha / 255), uchar(alpha));
	return result;
}

static void addRect(PlotItem::Vertices& vertices, const QRectF& rect, const QColor& color)
{
	vertices << vertex(rect.topLeft(), color) << vertex(rect.topRight(), color) << vertex(rect.bottomLeft(), color)
			 << vertex(rect.topRight(), color) << vertex(rect.bottomRight(), color) << vertex(rect.bottomLeft(), color);
}

PlotItem::PlotItem(QQuickItem* parent)
	: QQuickItem(parent)
{
	setFlag(ItemHasContents);
}

void PlotItem::registerType()
{
	qmlRegisterType<PlotItem>("Sound2Light", 1, 0, "PlotItem");
}

QObject* PlotItem::getSource() const
{
	return m_controller;
}

void PlotItem::setSource(QObject* value)
{
	if (m_controller) disconnect(m_controller, nullptr, this, nullptr);
	m_controller = qobject_cast<MainController*>(value);
	if (m_controller) connect(m_controller, &MainController::displayUpdate, this, &PlotItem::refresh);
	refresh();
}

void PlotItem::refresh()
{
	if (isVisible()) update();
}

QVector<QPointF> PlotItem::getSpectrumOutline() const
{
	const QVector<float>& spectrum = m_controller->getSpectrum();
	QVector<QPointF> points;
	points.reserve(spectrum.size() + 1);
	for (int i = 0; i < spectrum.size(); ++i) {
		points << QPointF(width() * i / spectrum.size(), height() * (1 - spectrum[i]));
	}
	points << QPointF(width(), height());
	return points;
}

QVector<PlotItem::Column> PlotItem::getColumns(int& capacity) const
{
	const BPMDetector& detector = m_controller->getBPMDetector();
	const auto& wave = detector.getWaveDisplay();
	const auto& colors = detector.getWaveColors();
	const QVector<bool>& onsets = detector.getOnsets();
	const float scale = m_controller->getFftGain() / 350;
	capacity = qMax(1, onsets.size());

	// after a restart there is less data than space
	const int size = qMin(onsets.size(), qMin(wave.size(), colors.size()));
	QVector<Column> columns;
	columns.reserve(size);
	for (int i = 0; i < size; ++i) {
		columns << Column{qMin(qAbs(wave.at(i) * scale), float(height() / 2)), onsets[i], colors.at(i)};
	}
	return columns;
}

PlotItem::Vertices PlotItem::createVertices() const
{
	Vertices vertices;
	addRect(vertices, QRectF(0, 0, width(), height()), BACKGROUND);
	if (!m_controller || width() <= 0 || height() <= 0) return vertices;

	if (m_type == Waveform) {
		int capacity;
		const QVector<Column> columns = getColumns(capacity);
		const qreal columnWidth = width() / capacity;
		const qreal middle = height() / 2;
		vertices.reserve(vertices.size() + columns.size() * 6 + 300);
		for (int i = 0; i < columns.size(); ++i) {
			const Column& column = columns[i];
			addRect(vertices, QRectF(i * columnWidth, middle - column.height, columnWidth, 2 * column.height), column.color);
		}
		// on top of all columns:
		for (int i = 0; i < columns.size(); ++i) {
			if (columns[i].isOnset) addRect(vertices, QRectF(i * columnWidth - 1, 0, columnWidth + 1, height()), Qt::white);
		}
		return vertices;
	}

	const QVector<QPointF> points = getSpectrumOutline();
	vertices.reserve(vertices.size() + points.size() * 18);
	auto shade = [this](const QPointF& point) {
		const qreal level = 1 - point.y() / height();
		auto mix = [level](int bottom, int top) { return int(bottom + level * (top - bottom)); };
		return QColor(mix(SPECTRUM_BOTTOM.red(), SPECTRUM_TOP.red()), mix(SPECTRUM_BOTTOM.green(), SPECTRUM_TOP.green()),
					  mix(SPECTRUM_BOTTOM.blue(), SPECTRUM_TOP.blue()));
	};
	for (int i = 0; i + 1 < points.size(); ++i) {
		const QPointF& a = points[i];
		const QPointF& b = points[i + 1];
		const auto bottomA = vertex(QPointF(a.x(), height()), SPECTRUM_BOTTOM);
		vertices << vertex(a, shade(a)) << vertex(b, shade(b)) << bottomA
				 << vertex(b, shade(b)) << vertex(QPointF(b.x(), height()), SPECTRUM_BOTTOM) << bottomA;
	}
	// the outline fades out to both sides, so that it looks smooth without antialiasing by the graphics card:
	for (int i = 0; i + 1 < points.size(); ++i) {
		const QPointF& a = points[i];
		const QPointF& b = points[i + 1];
		const QLineF line(a, b);
		if (line.length() <= 0) continue;
		const QPointF normal(-line.dy() / line.length(), line.dx() / line.length());
		for (const QPointF& side : {normal, -normal}) {
			const auto outerA = vertex(a + side, SPECTRUM_TOP, 0);
			const auto innerB = vertex(b, SPECTRUM_TOP);
			vertices << vertex(a, SPECTRUM_TOP) << innerB << outerA
					 << innerB << vertex(b + side, SPECTRUM_TOP, 0) << outerA;
		}
	}
	return vertices;
}

QImage PlotItem::createImage(qreal devicePixelRatio) const
{
	QImage image((QSizeF(width(), height()) * devicePixelRatio).toSize().expandedTo(QSize(1, 1)), QImage::Format_RGB32);
	image.setDevicePixelRatio(devicePixelRatio);
	image.fill(BACKGROUND);
	if (!m_controller || width() <= 0 || height() <= 0) return image;

	QPainter painter(&image);
	if (m_type == Waveform) {
		int capacity;
		const QVector<Column> columns = getColumns(capacity);
		const qreal columnWidth = width() / capacity;
		for (int i = 0; i < columns.size(); ++i) {
			const Column& column = columns[i];
			painter.fillRect(QRectF(i * columnWidth, height() / 2 - column.height, columnWidth, 2 * column.height), column.color);
		}
		for (int i = 0; i < columns.size(); ++i) {
			if (columns[i].isOnset) painter.fillRect(QRectF(i * columnWidth - 1, 0, columnWidth + 1, height()), Qt::white);
		}
		return image;
	}

	QPainterPath path(QPointF(0, height()));
	for (const QPointF& point : getSpectrumOutline()) path.lineTo(point);
	QLinearGradient gradient(0, 0, 0, height());
	gradient.setColorAt(0, SPECTRUM_TOP);
	gradient.setColorAt(1, SPECTRUM_BOTTOM);
	painter.setRenderHint(QPainter::Antialiasing);
	painter.setPen(QPen(SPECTRUM_TOP, 1));
	painter.setBrush(gradient);
	painter.drawPath(path);
	return image;
}

QSGNode* PlotItem::updatePaintNode(QSGNode* oldNode, UpdatePaintNodeData*)
{
	if (width() <= 0 || height() <= 0) {
		delete oldNode;
		return nullptr;
	}

	if (window()->rendererInterface()->graphicsApi() == QSGRendererInterface::Software) {
		auto* node = static_cast<QSGImageNode*>(oldNode);
		if (!node) {
			node = window()->createImageNode();
			node->setOwnsTexture(true);
		}
		node->setTexture(window()->createTextureFromImage(createImage(window()->effectiveDevicePixelRatio())));
		node->setRect(boundingRect());
		return node;
	}

	auto* node = static_cast<QSGGeometryNode*>(oldNode);
	if (!node) {
		auto* geometry = new QSGGeometry(QSGGeometry::defaultAttributes_ColoredPoint2D(), 0);
		geometry->setDrawingMode(QSGGeometry::DrawTriangles);
		geometry->setVertexDataPattern(QSGGeometry::StreamPattern);
		node = new QSGGeometryNode;
		node->setGeometry(geometry);
		node->setMaterial(new QSGVertexColorMaterial);
		node->setFlags(QSGNode::OwnsGeometry | QSGNode::OwnsMaterial);
	}
	const Vertices vertices = createVertices();
	node->geometry()->allocate(vertices.size());
	std::copy(vertices.begin(), vertices.end(), node->geometry()->vertexDataAsColoredPoint2D());
	node->markDirty(QSGNode::DirtyGeometry);
	return node;
}

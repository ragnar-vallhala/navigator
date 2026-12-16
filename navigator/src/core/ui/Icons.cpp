/*
 * Copyright (C) 2026 NAVRobotec Pvt Ltd
 * Author: Ragnar Vallhala
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */
#include "core/ui/Icons.h"

#include <QFile>
#include <QHash>
#include <QIconEngine>
#include <QPainter>
#include <QRegularExpression>
#include <QStringList>
#include <QXmlStreamReader>
#include <QtMath>

#include <cmath>

namespace ui {
namespace {

constexpr qreal kGrid = 24.0;
constexpr qreal kStroke = 2.0;

const char *const kNames[] = {
#define NAVIGATOR_ICON_NAME(id, name) name,
    NAVIGATOR_ICON_LIST(NAVIGATOR_ICON_NAME)
#undef NAVIGATOR_ICON_NAME
};

// SVG elliptical arc (axis-aligned only) from path.currentPosition() to `end`,
// converted to centre form (SVG 1.1 appendix F.6.5).
void arcTo(QPainterPath &path, qreal rx, qreal ry, bool large, bool sweep,
           const QPointF &end) {
  const QPointF start = path.currentPosition();
  rx = std::abs(rx);
  ry = std::abs(ry);
  if (qFuzzyIsNull(rx) || qFuzzyIsNull(ry) || start == end) {
    path.lineTo(end);
    return;
  }
  const qreal x = (start.x() - end.x()) / 2.0;
  const qreal y = (start.y() - end.y()) / 2.0;
  const qreal lambda = (x * x) / (rx * rx) + (y * y) / (ry * ry);
  if (lambda > 1.0) { // radii too small to span the chord: scale them up
    rx *= std::sqrt(lambda);
    ry *= std::sqrt(lambda);
  }
  const qreal den = rx * rx * y * y + ry * ry * x * x;
  const qreal num = rx * rx * ry * ry - den;
  const qreal f =
      std::sqrt(qMax(0.0, num / den)) * (large == sweep ? -1.0 : 1.0);
  const qreal cx = f * rx * y / ry;
  const qreal cy = -f * ry * x / rx;
  const qreal from = std::atan2((y - cy) / ry, (x - cx) / rx);
  qreal span = std::atan2((-y - cy) / ry, (-x - cx) / rx) - from;
  if (!sweep && span > 0)
    span -= 2.0 * M_PI;
  else if (sweep && span < 0)
    span += 2.0 * M_PI;
  const QPointF centre(cx + (start.x() + end.x()) / 2.0,
                       cy + (start.y() + end.y()) / 2.0);
  // Qt measures angles counter-clockwise, SVG clockwise.
  path.arcTo(QRectF(centre.x() - rx, centre.y() - ry, 2 * rx, 2 * ry),
             -qRadiansToDegrees(from), -qRadiansToDegrees(span));
}

// "x,y x y ..." -> numbers. False on anything that is not a number.
bool numbers(const QString &text, QVector<qreal> &out) {
  static const QRegularExpression separator(QStringLiteral("[\\s,]+"));
  const QStringList parts = text.split(separator, Qt::SkipEmptyParts);
  for (const QString &part : parts) {
    bool ok = false;
    out.append(part.toDouble(&ok));
    if (!ok)
      return false;
  }
  return true;
}

// The path commands the icons use: M L H V C Q A Z, absolute or relative.
bool parsePathData(const QString &d, QPainterPath &path) {
  static const QRegularExpression token(QStringLiteral(
      R"re(\s*,?\s*(?:([MmLlHhVvCcQqAaZz])|([-+]?(?:\d+(?:\.\d*)?|\.\d+))))re"));
  QChar cmd;
  QVector<qreal> args;
  QPointF subpathStart;
  qsizetype pos = 0;
  const qsizetype end = d.trimmed().isEmpty() ? 0 : d.size();
  auto arity = [](QChar c) {
    switch (c.toUpper().unicode()) {
    case 'H':
    case 'V':
      return 1;
    case 'M':
    case 'L':
      return 2;
    case 'Q':
      return 4;
    case 'C':
      return 6;
    case 'A':
      return 7;
    default:
      return 0;
    }
  };
  while (pos < end) {
    const QRegularExpressionMatch m =
        token.match(d, pos, QRegularExpression::NormalMatch,
                    QRegularExpression::AnchorAtOffsetMatchOption);
    if (!m.hasMatch())
      return d.mid(pos).trimmed().isEmpty() && args.isEmpty();
    pos = m.capturedEnd();
    if (!m.captured(1).isEmpty()) {
      if (!args.isEmpty())
        return false; // the previous command is short of arguments
      cmd = m.captured(1).at(0);
      if (path.elementCount() == 0 && cmd.toUpper() != u'M')
        return false;
      if (cmd.toUpper() == u'Z') {
        path.closeSubpath();
        path.moveTo(subpathStart);
      }
      continue;
    }
    const int need = arity(cmd);
    if (need == 0)
      return false; // a number with no command, or after Z
    args.append(m.captured(2).toDouble());
    if (args.size() < need)
      continue;
    const QPointF cur = path.currentPosition();
    const QPointF base = cmd.isLower() ? cur : QPointF();
    auto point = [&](int i) { return base + QPointF(args[i], args[i + 1]); };
    switch (cmd.toUpper().unicode()) {
    case 'M':
      subpathStart = point(0);
      path.moveTo(subpathStart);
      cmd = cmd.isLower() ? u'l' : u'L'; // further pairs are line-to
      break;
    case 'L':
      path.lineTo(point(0));
      break;
    case 'H':
      path.lineTo(base.x() + args[0], cur.y());
      break;
    case 'V':
      path.lineTo(cur.x(), base.y() + args[0]);
      break;
    case 'Q':
      path.quadTo(point(0), point(2));
      break;
    case 'C':
      path.cubicTo(point(0), point(2), point(4));
      break;
    case 'A':
      if (!qFuzzyIsNull(args[2]))
        return false; // rotated ellipses are not supported
      arcTo(path, args[0], args[1], args[3] != 0, args[4] != 0, point(5));
      break;
    default:
      return false;
    }
    args.clear();
  }
  return args.isEmpty() && path.elementCount() > 0;
}

// The geometry attributes each element takes; required ones only, except a
// rect's rx.
QStringList geometryOf(const QString &element) {
  if (element == QLatin1String("line"))
    return {"x1", "y1", "x2", "y2"};
  if (element == QLatin1String("rect"))
    return {"x", "y", "width", "height"};
  if (element == QLatin1String("circle"))
    return {"cx", "cy", "r"};
  if (element == QLatin1String("ellipse"))
    return {"cx", "cy", "rx", "ry"};
  if (element == QLatin1String("path"))
    return {"d"};
  if (element == QLatin1String("polyline") ||
      element == QLatin1String("polygon"))
    return {"points"};
  return {};
}

bool parseShape(const QString &element, const QXmlStreamAttributes &attrs,
                IconShape &shape) {
  const QStringList required = geometryOf(element);
  if (required.isEmpty())
    return false;
  for (const QXmlStreamAttribute &a : attrs) {
    const QString key = a.name().toString();
    if (key == QLatin1String("fill")) {
      if (a.value() == QLatin1String("currentColor"))
        shape.filled = true;
      else if (a.value() != QLatin1String("none"))
        return false;
    } else if (!required.contains(key) && !(element == QLatin1String("rect") &&
                                            key == QLatin1String("rx"))) {
      return false;
    }
  }
  for (const QString &key : required)
    if (!attrs.hasAttribute(key))
      return false;

  if (element == QLatin1String("path"))
    return parsePathData(attrs.value("d").toString(), shape.path);

  if (element == QLatin1String("polyline") ||
      element == QLatin1String("polygon")) {
    QVector<qreal> n;
    if (!numbers(attrs.value("points").toString(), n) || n.size() < 4 ||
        n.size() % 2 != 0)
      return false;
    shape.path.moveTo(n[0], n[1]);
    for (int i = 2; i < n.size(); i += 2)
      shape.path.lineTo(n[i], n[i + 1]);
    if (element == QLatin1String("polygon"))
      shape.path.closeSubpath();
    return true;
  }

  QVector<qreal> v;
  for (const QString &key : required)
    if (!numbers(attrs.value(key).toString(), v))
      return false;
  if (v.size() != required.size())
    return false;
  if (element == QLatin1String("line")) {
    shape.path.moveTo(v[0], v[1]);
    shape.path.lineTo(v[2], v[3]);
  } else if (element == QLatin1String("circle")) {
    shape.path.addEllipse(QPointF(v[0], v[1]), v[2], v[2]);
  } else if (element == QLatin1String("ellipse")) {
    shape.path.addEllipse(QPointF(v[0], v[1]), v[2], v[3]);
  } else { // rect
    QVector<qreal> rx;
    if (attrs.hasAttribute("rx") &&
        (!numbers(attrs.value("rx").toString(), rx) || rx.size() != 1))
      return false;
    const QRectF r(v[0], v[1], v[2], v[3]);
    if (rx.isEmpty())
      shape.path.addRect(r);
    else
      shape.path.addRoundedRect(r, rx[0], rx[0]);
  }
  return true;
}

const QVector<IconShape> &shapesOf(Icon id) {
  static QHash<int, QVector<IconShape>> cache; // GUI thread only, like QIcon
  auto it = cache.find(int(id));
  if (it == cache.end()) {
    QFile file(QStringLiteral(":/icons/%1.svg").arg(iconName(id)));
    QString error = QStringLiteral("cannot open");
    QVector<IconShape> shapes;
    if (file.open(QIODevice::ReadOnly))
      shapes = parseIconSvg(file.readAll(), &error);
    if (shapes.isEmpty())
      qWarning("icon %s: %s", qPrintable(file.fileName()), qPrintable(error));
    it = cache.insert(int(id), shapes);
  }
  return *it;
}

void drawIcon(QPainter &p, const QRectF &rect, Icon id, const QColor &colour) {
  const qreal side = qMin(rect.width(), rect.height());
  p.save();
  p.setRenderHint(QPainter::Antialiasing);
  p.translate(rect.center() - QPointF(side / 2, side / 2));
  p.scale(side / kGrid, side / kGrid);
  p.setPen(QPen(colour, kStroke, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
  for (const IconShape &shape : shapesOf(id)) {
    p.setBrush(shape.filled ? QBrush(colour) : QBrush(Qt::NoBrush));
    p.drawPath(shape.path);
  }
  p.restore();
}

// Draws the vectors at the size asked for, so one QIcon is sharp on every
// screen scale.
class Engine : public QIconEngine {
public:
  Engine(Icon id, const IconTint &tint) : id_(id), tint_(tint) {}

  void paint(QPainter *painter, const QRect &rect, QIcon::Mode mode,
             QIcon::State state) override {
    drawIcon(*painter, QRectF(rect), id_, colour(mode, state));
  }

  QPixmap pixmap(const QSize &size, QIcon::Mode mode,
                 QIcon::State state) override {
    QPixmap pm(size);
    pm.fill(Qt::transparent);
    QPainter p(&pm);
    paint(&p, QRect(QPoint(0, 0), size), mode, state);
    return pm;
  }

  QIconEngine *clone() const override { return new Engine(id_, tint_); }

private:
  QColor colour(QIcon::Mode mode, QIcon::State state) const {
    if (mode == QIcon::Disabled)
      return tint_.disabled;
    if (state == QIcon::On && tint_.on.isValid())
      return tint_.on;
    if (mode == QIcon::Normal || !tint_.selected.isValid())
      return tint_.normal;
    return tint_.selected;
  }

  Icon id_;
  IconTint tint_;
};

} // namespace

QVector<Icon> allIcons() {
  QVector<Icon> out;
  for (int i = 0; i < int(std::size(kNames)); ++i)
    out.append(Icon(i));
  return out;
}

QString iconName(Icon id) { return QString::fromLatin1(kNames[int(id)]); }

QIcon icon(Icon id, const IconTint &tint) {
  return QIcon(new Engine(id, tint)); // QIcon owns the engine
}

QPixmap iconPixmap(Icon id, const QColor &colour, int px, qreal dpr) {
  QPixmap pm(QSize(px, px) * dpr);
  pm.fill(Qt::transparent);
  QPainter p(&pm);
  drawIcon(p, QRectF(pm.rect()), id, colour);
  p.end();
  pm.setDevicePixelRatio(dpr);
  return pm;
}

QVector<IconShape> parseIconSvg(const QByteArray &svg, QString *error) {
  auto fail = [error](const QString &why) {
    if (error)
      *error = why;
    return QVector<IconShape>();
  };
  // The root is the same in every file: it carries the line style.
  static const QHash<QString, QString> kRoot = {{"width", "24"},
                                                {"height", "24"},
                                                {"viewBox", "0 0 24 24"},
                                                {"fill", "none"},
                                                {"stroke", "currentColor"},
                                                {"stroke-width", "2"},
                                                {"stroke-linecap", "round"},
                                                {"stroke-linejoin", "round"}};
  QXmlStreamReader xml(svg);
  if (!xml.readNextStartElement() || xml.name() != QLatin1String("svg"))
    return fail(QStringLiteral("no <svg> root"));
  const QXmlStreamAttributes root = xml.attributes();
  for (auto it = kRoot.begin(); it != kRoot.end(); ++it)
    if (root.value(it.key()) != it.value())
      return fail(
          QStringLiteral("root needs %1=\"%2\"").arg(it.key(), it.value()));
  if (root.size() != kRoot.size())
    return fail(QStringLiteral("unsupported attribute on <svg>"));

  QVector<IconShape> shapes;
  while (xml.readNextStartElement()) {
    const QString element = xml.name().toString();
    IconShape shape;
    if (!parseShape(element, xml.attributes(), shape))
      return fail(QStringLiteral("line %1: unsupported or malformed <%2>")
                      .arg(xml.lineNumber())
                      .arg(element));
    shapes.append(shape);
    if (xml.readNextStartElement())
      return fail(QStringLiteral("nested elements are not supported"));
  }
  if (xml.hasError())
    return fail(xml.errorString());
  if (shapes.isEmpty())
    return fail(QStringLiteral("no shapes"));
  return shapes;
}

} // namespace ui

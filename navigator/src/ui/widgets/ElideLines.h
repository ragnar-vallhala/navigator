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
#pragma once

// A credit line shown in a small place: cut to fit, but never so that the
// provider's name is lost (the licences ask for it to be visible). The full
// text belongs in a tooltip.

#include <QFont>
#include <QFontMetrics>
#include <QString>
#include <QStringList>

// The provider names a credit line must still show when it is cut to fit: the
// first of these the text holds, or "" (then the beginning is what stays).
inline QString creditProviderName(const QString &text) {
  static const QStringList names = {
      QStringLiteral("EOX IT Services GmbH"), QStringLiteral("Esri"),
      QStringLiteral("OpenTopoMap"), QStringLiteral("OpenStreetMap"),
      QStringLiteral("Copernicus DEM")};
  for (const QString &n : names)
    if (text.contains(n))
      return n;
  return QString();
}

// One line of at most `width` px. Text that fits is returned as it is; longer
// text is cut with an ellipsis, but a `keep` (a provider's name) stays: the
// start of the line, an ellipsis, the name, and an ellipsis if more follows.
inline QString elideKeeping(const QFont &font, const QString &text, int width,
                            const QString &keep) {
  const QFontMetrics fm(font);
  if (width < 1 || fm.horizontalAdvance(text) <= width)
    return text;
  const QString dots(QChar(0x2026));
  const int at = keep.isEmpty() ? -1 : text.indexOf(keep);
  // Without a name to keep, or when the plain cut still shows it.
  const QString plain = fm.elidedText(text, Qt::ElideRight, width);
  if (at < 0 || plain.contains(keep))
    return plain;
  const QString tail = text.mid(at + keep.size()).isEmpty() ? QString() : dots;
  const int fixed = fm.horizontalAdvance(keep + tail + dots);
  if (fixed >= width) // not even the name fits whole
    return fm.elidedText(text.mid(at), Qt::ElideRight, width);
  const QString head =
      fm.elidedText(text.left(at), Qt::ElideRight, width - fixed);
  // A head that already ends in the ellipsis does not need a second one.
  return head + (head.endsWith(dots) ? QString() : dots) + keep + tail;
}

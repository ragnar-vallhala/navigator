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

// A long text shown in a small place: word wrapped to `width`, and when that
// takes more than `maxLines` lines the rest is cut off with an ellipsis at the
// end of the last line. Short text comes back unchanged. The full text belongs
// in a tooltip.

#include <QFontMetrics>
#include <QString>
#include <QStringList>
#include <QTextLayout>
#include <QTextOption>

inline QString elideToLines(const QFont &font, const QString &text, int width,
                            int maxLines) {
  if (text.isEmpty() || width < 1 || maxLines < 1)
    return text;
  QTextLayout layout(text, font);
  QTextOption opt;
  opt.setWrapMode(QTextOption::WordWrap);
  layout.setTextOption(opt);
  QStringList lines;
  int start = 0;
  layout.beginLayout();
  for (;;) {
    QTextLine line = layout.createLine();
    if (!line.isValid())
      break;
    line.setLineWidth(width);
    if (static_cast<int>(lines.size()) == maxLines - 1) {
      // The last line allowed: the rest of the text, cut to fit.
      const QString rest = text.mid(line.textStart()).simplified();
      layout.endLayout();
      const QFontMetrics fm(font);
      const QString last = fm.horizontalAdvance(rest) <= width
                               ? rest
                               : fm.elidedText(rest, Qt::ElideRight, width);
      lines << last;
      return lines.join(QLatin1Char('\n'));
    }
    lines << text.mid(line.textStart(), line.textLength()).trimmed();
    start = line.textStart() + line.textLength();
  }
  layout.endLayout();
  Q_UNUSED(start);
  return lines.join(QLatin1Char('\n'));
}

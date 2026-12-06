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

#include <QLabel>
#include <QString>

// A status pill that is on screen only while it has something to say. With no
// text, or the placeholder dash, it is hidden instead of drawing an empty
// bordered strip; the next real text brings it back.
//
// setText hides QLabel::setText on purpose and is not virtual: hold the pill
// as a StatePill (not a QLabel) so the call reaches it.
class StatePill : public QLabel {
public:
  using QLabel::QLabel;

  // The text that means "nothing to show".
  static bool isEmptyText(const QString &t) {
    return t.isEmpty() || t == QStringLiteral("—");
  }

  void setText(const QString &t) {
    QLabel::setText(t);
    setVisible(!isEmptyText(t));
  }
};

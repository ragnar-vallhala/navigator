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

#include "core/ui/Icons.h"

#include <QAbstractButton>

namespace ui {

// Gives a button its library icon, in the colour dark.qss writes that role's
// text in. The role is the button's objectName, so call this again when a
// button changes role (Connect/Disconnect).
inline void setButtonIcon(QAbstractButton *button, Icon id) {
  const QString role = button->objectName();
  QColor colour = Theme::kText;
  if (role == QLatin1String("SuccessButton"))
    colour = Theme::kOk;
  else if (role == QLatin1String("DangerButton"))
    colour = Theme::kDanger;
  button->setIcon(icon(id, {colour, Theme::kTextDim, {}, {}}));
}

} // namespace ui

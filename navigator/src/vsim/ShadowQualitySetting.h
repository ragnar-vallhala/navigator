// The user's shadow quality choice and how it is stored.
//
// One QSettings string, "simulator/shadowQuality": "high" or "low". Nothing
// stored (or anything else) reads as High, the renderer's own default, so a
// fresh profile looks exactly as it did before the setting existed.
#pragma once

#include "ShadowCascades.h"

#include <QSettings>
#include <QString>

namespace vsim {

inline constexpr const char *kShadowQualityKey = "simulator/shadowQuality";

inline ShadowQuality loadShadowQuality(const QSettings &s) {
  const QString v =
      s.value(QLatin1String(kShadowQualityKey)).toString().toLower();
  return v == QLatin1String("low") ? ShadowQuality::Low : ShadowQuality::High;
}

inline void saveShadowQuality(QSettings &s, ShadowQuality q) {
  s.setValue(QLatin1String(kShadowQualityKey), q == ShadowQuality::Low
                                                   ? QStringLiteral("low")
                                                   : QStringLiteral("high"));
}

} // namespace vsim

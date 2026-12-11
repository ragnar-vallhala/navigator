#pragma once
// Test helper: the OpenGL format the app asks for in main(), for the tests that
// draw with the real renderer. Core profile, 4x MSAA, and the newest version
// the platform offers (macOS stops at 4.1; elsewhere 4.6). Without a default
// format the platform may hand out a legacy context that the shaders reject.
// Call setAppSurfaceFormat() in initTestCase(), before the first GL window.
#include <QSurfaceFormat>

namespace testenv {
inline void setAppSurfaceFormat() {
  QSurfaceFormat fmt;
#ifdef Q_OS_MACOS
  fmt.setVersion(4, 1);
#else
  fmt.setVersion(4, 6);
#endif
  fmt.setProfile(QSurfaceFormat::CoreProfile);
  fmt.setSamples(4);
  QSurfaceFormat::setDefaultFormat(fmt);
}
} // namespace testenv

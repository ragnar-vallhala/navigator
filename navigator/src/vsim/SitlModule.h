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

#include "EngineRouter.h"
#include <QByteArray>
#include <QString>
#include <QStringList>

#include "vayu_sitl_abi.h"

// Runtime loader for libvayu_sitl -- the firmware compiled for the host.
//
// Navigator does not link the firmware. It loads the module at runtime and
// calls through the vtable in vayu_sitl_abi.h, so the GCS and the firmware
// build and ship independently, and a firmware crash is a failed load or a
// dead simulator rather than a dead GCS.
//
// Loading is lazy and never fatal: if the module is missing or its ABI does
// not match, available() stays false and the app runs with the simulator
// disabled -- the same degraded state as a -DNAVIGATOR_SITL=OFF build. Callers
// must check available() before api().
//
// One instance per process, because the engine holds global state and boots
// once (see vayu_sitl_abi.h). Hence a singleton rather than an ownable object.
class SitlModule {
public:
  // Loads on first call; subsequent calls return the same result without
  // retrying, so a missing module costs one failed load, not one per caller.
  static SitlModule &instance();

  bool available() const { return api_ != nullptr; }

  // Valid only when available(). Null otherwise, so a caller that skips the
  // check crashes here rather than somewhere further downstream.
  const vayu_sitl_api_t *api() const { return api_; }

  // Human-readable reason the load failed, for the UI and the log. Empty when
  // the module loaded.
  // At process exit: stop the engine's own threads (the RC feeder and the UART2
  // reader) and wait for them, so they do not run on into a torn-down process.
  // Final: the engine cannot be restarted afterwards, so call it once the last
  // SimWorker has stopped, never on a simulator Stop (Stop then Start reuses
  // the same engine). Does nothing when no module was ever loaded (it does not
  // load one), when the module predates the call (ABI < 6), or on a second call.
  static void shutdownIfLoaded();

  // Tests only: stand in for the loaded module with a stub vtable (null clears
  // it). Lets a test see which engine calls a SimWorker call makes.
  void setApiForTest(const vayu_sitl_api_t *api) {
    api_ = api;
    stopped_ = false;
  }

  QString error() const { return error_; }

  // Absolute path of the module actually loaded; empty if none was.
  QString path() const { return path_; }

  // Which firmware this module is, as it stamped itself at build time. Empty
  // if nothing is loaded. Worth showing wherever the UI names the sim: the ABI
  // check only proves the layout matches, so without this a stale engine looks
  // exactly like a current one.
  QString buildId() const { return buildId_; }

  // Hand a NavLink frame to the loaded sim, exactly as it would go out on the
  // wire to a real board: the firmware's own parser, router and command gates
  // see it. Returns false if no module is loaded.
  //
  // This is the ONLY way a host should drive firmware behaviour. Calling
  // firmware functions directly skips the gates -- which is how a geometry
  // command once looked applied while the firmware flew the default mix.
  bool send(const QByteArray &frame) const;

  // Where send() runs the injection. SimWorker installs its enqueue while the
  // engine loop runs, so the frame reaches the UART on the stepping thread
  // instead of racing run_step() from the GUI thread; empty = run at once.
  vsim::EngineRouter &router() const { return router_; }

  // The paths that were tried, in order, for a "why can't it find it" message.
  static QStringList searchPaths();

  // Why `candidate` failed QLibrary::load(), given that call's errorString().
  // "not found" / "no such directory" only when the file really is absent;
  // otherwise the loader's own text (wrong ABI/architecture, missing symbol or
  // dependency, not a shared object), because the file being there makes
  // "not found" misleading.
  static QString loadFailureReason(const QString &candidate,
                                   const QString &libraryError);

private:
  SitlModule();

  const vayu_sitl_api_t *api_ = nullptr;
  bool stopped_ = false; // stop_and_join has run
  QString error_;
  QString path_;
  QString buildId_;
  mutable vsim::EngineRouter router_;
};

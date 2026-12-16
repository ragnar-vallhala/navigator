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

#include "SecretBackend.h"

#include <QObject>

// The OS keychain through QtKeychain: libsecret / KWallet on Linux, the Keychain
// on macOS, the Credential Manager on Windows. Every call returns at once; the
// answer comes from the event loop of the thread that made the call (the
// engine's worker), so a locked keyring and its unlock prompt never stall the
// link. An answer that has not come in `timeoutMs` is reported as Locked: the
// user may still be at the prompt, and the key may be in there.
//
// Never lets QtKeychain fall back to its own plain QSettings store (insecure
// fallback is off). The key is handled as binary data and our copies are wiped;
// QtKeychain's job object keeps its own copy until it is deleted.
class QtKeychainBackend : public QObject, public SecretBackend {
  Q_OBJECT
public:
  explicit QtKeychainBackend(QObject *parent = nullptr, int timeoutMs = 10000);

  QString name() const override;
  void read(const QString &account, ReadDone done) override;
  void write(const QString &account, const Key &key, WriteDone done) override;
  void remove(const QString &account, WriteDone done) override;

  // Tests only: pretend a keyring is (1) or is not (0) reachable; -1 asks the
  // system again.
  static void setReachableForTest(int reachable);
  // How QtKeychain's errors map to ours (see SecretBackend::Status).
  static Status mapError(int qtKeychainError);

private:
  int m_timeoutMs;
};

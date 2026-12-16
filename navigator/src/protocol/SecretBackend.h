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

#include "SecureLink.h"

#include <QString>
#include <functional>

// Where a link key can live besides the key file: the operating system's
// keychain (libsecret / KWallet, macOS Keychain, Windows Credential Manager).
// The interface is asynchronous on purpose: a locked keyring may show an unlock
// prompt and take many seconds, and the thread that owns the link (the engine
// worker) must never wait on it. Callbacks run on the thread that called, from
// its event loop, never inside the call.
//
// Nothing here logs, or puts a key into an error string.
class SecretBackend {
public:
  using Key = SecureLink::Key;

  enum class Status {
    Ok,
    NotFound,  // no such entry (read) -- not an error
    NoBackend, // there is no keychain on this machine (no keyring service
               // running, library missing): fall back to the key file
    Locked,    // a keychain exists but did not give the secret: locked, an
               // unlock prompt unanswered, access denied, or too slow. NOT the
               // same as NoBackend: the key may be in there.
    Error,     // anything else
  };

  using ReadDone = std::function<void(Status, const Key &)>;
  using WriteDone = std::function<void(Status)>;

  virtual ~SecretBackend() = default;

  // What the pilot reads: "the OS keychain".
  virtual QString name() const = 0;

  // `account` is the vehicle's UID as 24 hex characters.
  virtual void read(const QString &account, ReadDone done) = 0;
  virtual void write(const QString &account, const Key &key,
                     WriteDone done) = 0;
  // NotFound counts as success for the caller (it is gone either way).
  virtual void remove(const QString &account, WriteDone done) = 0;
};

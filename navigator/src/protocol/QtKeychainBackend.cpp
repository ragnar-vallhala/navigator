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
#include "QtKeychainBackend.h"

extern "C" {
#include "monocypher.h"
}

#include <QLibrary>
#include <QLoggingCategory>
#include <QTimer>
#if defined(Q_OS_LINUX) || defined(Q_OS_FREEBSD)
#include <QDBusConnection>
#include <QDBusConnectionInterface>
#endif
#include <memory>
#include <qtkeychain/keychain.h>

namespace {
const QString kService = QStringLiteral("Navigator link keys");

// On Linux the keychain is a service on the session bus (GNOME Keyring and
// KeePassXC: org.freedesktop.secrets; KDE: kwalletd). QtKeychain reports "no bus"
// or "no service" as a generic OtherError, which is indistinguishable from a
// real failure; here the question is asked directly, so that a machine with no
// keyring is NoBackend (the key goes to the file, quietly) and only a keyring
// that exists but does not answer is Locked or Error. A service that is
// installed but not running counts as reachable when the bus can start it.
int g_reachableOverride = -1;

bool keyringReachable() {
  if (g_reachableOverride >= 0)
    return g_reachableOverride != 0;
#if defined(Q_OS_LINUX) || defined(Q_OS_FREEBSD)
  QDBusConnection bus = QDBusConnection::sessionBus();
  if (!bus.isConnected())
    return false;
  QDBusConnectionInterface *i = bus.interface();
  if (!i)
    return false;
  static const char *const names[] = {"org.freedesktop.secrets",
                                      "org.kde.kwalletd6", "org.kde.kwalletd5",
                                      "org.kde.kwalletd"};
  const QStringList activatable = i->activatableServiceNames().value();
  for (const char *n : names) {
    const QString name = QString::fromLatin1(n);
    if (i->isServiceRegistered(name).value() || activatable.contains(name))
      return true;
  }
  return false;
#else
  return true; // macOS Keychain and the Windows Credential Manager are always there
#endif
}

Q_LOGGING_CATEGORY(lcKeychain, "navigator.keychain")

// Says why the keychain is not used, once per run, so a user report tells which
// case it is: no session bus, no Secret Service / KWallet on it, or libsecret
// that failed to load (with the loader's own message).
void logNoBackendOnce(const QString &detail) {
  static bool logged = false;
  if (logged)
    return;
  logged = true;
  QString why = detail;
#if defined(Q_OS_LINUX) || defined(Q_OS_FREEBSD)
  QLibrary lib(QStringLiteral("secret-1"), 0);
  if (lib.load())
    why += QStringLiteral(" (libsecret loaded)");
  else
    why += QStringLiteral(" (libsecret failed to load: ") + lib.errorString() +
           QLatin1Char(')');
#endif
  qCWarning(lcKeychain).noquote()
      << "OS keychain not used, link keys stay in the protected file:" << why;
}

// One answer per operation: the job's or the timeout's, whichever is first.
struct Once {
  bool answered = false;
};
} // namespace

QtKeychainBackend::QtKeychainBackend(QObject *parent, int timeoutMs)
    : QObject(parent), m_timeoutMs(timeoutMs) {}

QString QtKeychainBackend::name() const {
#if defined(Q_OS_MACOS)
  return QStringLiteral("macOS Keychain");
#elif defined(Q_OS_WIN)
  return QStringLiteral("Windows Credential Manager");
#else
  return QStringLiteral("OS keychain");
#endif
}

void QtKeychainBackend::setReachableForTest(int r) { g_reachableOverride = r; }

SecretBackend::Status QtKeychainBackend::mapError(int e) {
  switch (static_cast<QKeychain::Error>(e)) {
  case QKeychain::NoError:
    return Status::Ok;
  case QKeychain::EntryNotFound:
    return Status::NotFound;
  case QKeychain::AccessDeniedByUser:
  case QKeychain::AccessDenied:
    return Status::Locked;
  case QKeychain::NoBackendAvailable:
  case QKeychain::NotImplemented:
    return Status::NoBackend;
  case QKeychain::CouldNotDeleteEntry:
  case QKeychain::OtherError:
    return Status::Error;
  }
  return Status::Error;
}

void QtKeychainBackend::read(const QString &account, ReadDone done) {
  if (!keyringReachable()) {
    logNoBackendOnce(
        QStringLiteral("no Secret Service or KWallet on the session bus"));
    QTimer::singleShot(0, this, [done] {
      Key none{};
      done(Status::NoBackend, none);
    });
    return;
  }
  auto *job = new QKeychain::ReadPasswordJob(kService, this);
  job->setAutoDelete(true);
  job->setInsecureFallback(false);
  job->setKey(account);
  auto once = std::make_shared<Once>();
  connect(job, &QKeychain::Job::finished, this,
          [once, done, job](QKeychain::Job *) {
            if (once->answered)
              return;
            once->answered = true;
            Key key{};
            Status s = mapError(job->error());
            if (s == Status::NoBackend)
              logNoBackendOnce(job->errorString());
            if (s == Status::Ok) {
              QByteArray d = job->binaryData();
              if (d.size() == int(key.size()))
                std::memcpy(key.data(), d.constData(), key.size());
              else
                s = Status::Error;
              crypto_wipe(d.data(), size_t(d.size()));
            }
            done(s, key);
            crypto_wipe(key.data(), key.size());
          });
  QTimer::singleShot(m_timeoutMs, this, [once, done] {
    if (once->answered)
      return;
    once->answered = true;
    Key none{};
    done(Status::Locked, none);
  });
  job->start();
}

void QtKeychainBackend::write(const QString &account, const Key &key,
                              WriteDone done) {
  if (!keyringReachable()) {
    logNoBackendOnce(
        QStringLiteral("no Secret Service or KWallet on the session bus"));
    QTimer::singleShot(0, this, [done] { done(Status::NoBackend); });
    return;
  }
  auto *job = new QKeychain::WritePasswordJob(kService, this);
  job->setAutoDelete(true);
  job->setInsecureFallback(false);
  job->setKey(account);
  QByteArray d(reinterpret_cast<const char *>(key.data()), int(key.size()));
  job->setBinaryData(d);
  crypto_wipe(d.data(), size_t(d.size()));
  auto once = std::make_shared<Once>();
  connect(job, &QKeychain::Job::finished, this,
          [once, done, job](QKeychain::Job *) {
            if (once->answered)
              return;
            once->answered = true;
            const Status ws = mapError(job->error());
            if (ws == Status::NoBackend)
              logNoBackendOnce(job->errorString());
            done(ws);
          });
  QTimer::singleShot(m_timeoutMs, this, [once, done] {
    if (once->answered)
      return;
    once->answered = true;
    done(Status::Locked);
  });
  job->start();
}

void QtKeychainBackend::remove(const QString &account, WriteDone done) {
  if (!keyringReachable()) {
    logNoBackendOnce(
        QStringLiteral("no Secret Service or KWallet on the session bus"));
    QTimer::singleShot(0, this, [done] { done(Status::NoBackend); });
    return;
  }
  auto *job = new QKeychain::DeletePasswordJob(kService, this);
  job->setAutoDelete(true);
  job->setKey(account);
  auto once = std::make_shared<Once>();
  connect(job, &QKeychain::Job::finished, this,
          [once, done, job](QKeychain::Job *) {
            if (once->answered)
              return;
            once->answered = true;
            const Status s = mapError(job->error());
            if (s == Status::NoBackend)
              logNoBackendOnce(job->errorString());
            done(s == Status::NotFound ? Status::Ok : s);
          });
  QTimer::singleShot(m_timeoutMs, this, [once, done] {
    if (once->answered)
      return;
    once->answered = true;
    done(Status::Locked);
  });
  job->start();
}

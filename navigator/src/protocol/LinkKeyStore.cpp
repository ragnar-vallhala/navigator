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
#include "LinkKeyStore.h"

extern "C" {
#include "monocypher.h"
#include "navlink_sec.h"
}

#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QSaveFile>
#include <cstring>

namespace {

constexpr char kMagic[4] = {'N', 'L', 'K', 'S'};
constexpr uint8_t kVersion = 1;     // the key is in the file
constexpr uint8_t kVersionMeta = 2; // meta only: the key is in the keychain
// v1: magic 4, version 1, uid 12, key 32, boot ctr 4 (LE), crc32 4 (LE)
constexpr int kFileLen = 4 + 1 + 12 + 32 + 4 + 4;
// v2: magic 4, version 1, uid 12, key id 4 (LE), boot ctr 4 (LE), crc32 4 (LE)
constexpr int kMetaLen = 4 + 1 + 12 + 4 + 4 + 4;

const char *const kWords[256] = {
#include "LinkKeyWords.inc"
};

void put32(uint8_t *p, uint32_t v) {
  for (int i = 0; i < 4; ++i)
    p[i] = uint8_t(v >> (8 * i));
}
uint32_t get32(const uint8_t *p) {
  return uint32_t(p[0]) | uint32_t(p[1]) << 8 | uint32_t(p[2]) << 16 |
         uint32_t(p[3]) << 24;
}

// A typo and truncation guard on the file, not a MAC: the file is the secret.
uint32_t fileCrc(const uint8_t *p, size_t n) {
  uint32_t c = 0xFFFFFFFFu;
  for (size_t i = 0; i < n; ++i) {
    c ^= p[i];
    for (int k = 0; k < 8; ++k)
      c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
  }
  return ~c;
}

QByteArray encode(const LinkKeyStore::Record &r) {
  uint8_t b[kFileLen];
  std::memcpy(b, kMagic, 4);
  b[4] = kVersion;
  std::memcpy(b + 5, r.uid.data(), 12);
  std::memcpy(b + 17, r.key.data(), 32);
  put32(b + 49, r.lastBootCtr);
  put32(b + 53, fileCrc(b, 53));
  QByteArray out(reinterpret_cast<const char *>(b), kFileLen);
  crypto_wipe(b, sizeof b);
  return out;
}

bool decode(const QByteArray &d, LinkKeyStore::Record *r) {
  if (d.size() != kFileLen)
    return false;
  const auto *b = reinterpret_cast<const uint8_t *>(d.constData());
  if (std::memcmp(b, kMagic, 4) != 0 || b[4] != kVersion)
    return false;
  if (fileCrc(b, 53) != get32(b + 53))
    return false;
  std::memcpy(r->uid.data(), b + 5, 12);
  std::memcpy(r->key.data(), b + 17, 32);
  r->lastBootCtr = get32(b + 49);
  return true;
}

QByteArray encodeMeta(const LinkKeyStore::Meta &m) {
  uint8_t b[kMetaLen];
  std::memcpy(b, kMagic, 4);
  b[4] = kVersionMeta;
  std::memcpy(b + 5, m.uid.data(), 12);
  put32(b + 17, m.keyId);
  put32(b + 21, m.lastBootCtr);
  put32(b + 25, fileCrc(b, 25));
  return QByteArray(reinterpret_cast<const char *>(b), kMetaLen);
}

bool decodeMeta(const QByteArray &d, LinkKeyStore::Meta *m) {
  if (d.size() != kMetaLen)
    return false;
  const auto *b = reinterpret_cast<const uint8_t *>(d.constData());
  if (std::memcmp(b, kMagic, 4) != 0 || b[4] != kVersionMeta)
    return false;
  if (fileCrc(b, 25) != get32(b + 25))
    return false;
  std::memcpy(m->uid.data(), b + 5, 12);
  m->keyId = get32(b + 17);
  m->lastBootCtr = get32(b + 21);
  m->inFile = false;
  return true;
}

} // namespace

LinkKeyStore::LinkKeyStore(const QString &dir) : m_dir(dir) {}

QString LinkKeyStore::describe(Protection p) {
  switch (p) {
  case Protection::FilePermissionsOnly:
#ifdef Q_OS_WIN
    // QFile::setPermissions does not touch NTFS ACLs: the file is protected by
    // living in the user's own profile folder, nothing more.
    return QStringLiteral("Keys are kept in a file in your Windows user "
                          "profile, protected by your Windows account. They "
                          "are not encrypted by the Windows credential store.");
#else
    return QStringLiteral("Keys are kept in files only you can read. They are "
                          "not encrypted by the operating system keychain.");
#endif
  }
  return {};
}

QString LinkKeyStore::uidText(const Uid &uid) {
  return QString::fromLatin1(
      QByteArray(reinterpret_cast<const char *>(uid.data()), 12).toHex());
}

QString LinkKeyStore::pathFor(const Uid &uid) const {
  return QDir(m_dir).filePath(uidText(uid) + QStringLiteral(".key"));
}

namespace {
// Replace the record file for `uid` with `data`, mode 0600 in a 0700 folder.
// `data` is wiped. The old file's bytes are overwritten first when `scrub`.
bool writeRecord(const QString &dir, const QString &path, QByteArray data,
                 bool scrub) {
  auto wipe = [&] { crypto_wipe(data.data(), size_t(data.size())); };
  if (dir.isEmpty()) {
    wipe();
    return false; // no folder chosen: never write into the working directory
  }
  QDir d(dir);
  if (!d.exists() && !d.mkpath(QStringLiteral("."))) {
    wipe();
    return false;
  }
  QFile::setPermissions(dir, QFileDevice::ReadOwner | QFileDevice::WriteOwner |
                                 QFileDevice::ExeOwner);
  if (scrub) {
    QFile old(path);
    if (old.open(QIODevice::ReadWrite)) {
      const QByteArray zeros(int(old.size()), '\0');
      old.write(zeros);
      old.flush();
    }
  }
  QSaveFile f(path);
  if (!f.open(QIODevice::WriteOnly)) {
    wipe();
    return false;
  }
  // Before any byte goes in.
  f.setPermissions(QFileDevice::ReadOwner | QFileDevice::WriteOwner);
  const bool ok = f.write(data) == data.size();
  wipe();
  if (!ok) {
    f.cancelWriting();
    return false;
  }
  return f.commit();
}
} // namespace

bool LinkKeyStore::save(const Record &r) {
  return writeRecord(m_dir, pathFor(r.uid), encode(r), false);
}

bool LinkKeyStore::saveMeta(const Meta &m) {
  // An existing record may hold the key (v1): overwrite its bytes first.
  return writeRecord(m_dir, pathFor(m.uid), encodeMeta(m), true);
}

std::optional<LinkKeyStore::Meta> LinkKeyStore::meta(const Uid &uid) const {
  if (m_dir.isEmpty())
    return std::nullopt;
  QFile f(pathFor(uid));
  if (!f.open(QIODevice::ReadOnly))
    return std::nullopt;
  QByteArray d = f.readAll();
  Meta m;
  if (decodeMeta(d, &m)) {
    if (m.uid != uid)
      return std::nullopt;
    return m;
  }
  Record r;
  const bool ok = decode(d, &r);
  crypto_wipe(d.data(), size_t(d.size()));
  if (!ok || r.uid != uid)
    return std::nullopt;
  m.uid = uid;
  m.keyId = SecureLink::keyIdFor(r.key);
  m.lastBootCtr = r.lastBootCtr;
  m.inFile = true;
  crypto_wipe(r.key.data(), r.key.size());
  return m;
}

QList<LinkKeyStore::Meta> LinkKeyStore::metas() const {
  QList<Meta> out;
  for (const Uid &u : vehicles())
    if (auto m = meta(u))
      out.append(*m);
  return out;
}

std::optional<LinkKeyStore::Record> LinkKeyStore::load(const Uid &uid) const {
  if (m_dir.isEmpty())
    return std::nullopt;
  QFile f(pathFor(uid));
  if (!f.open(QIODevice::ReadOnly))
    return std::nullopt;
  QByteArray d = f.readAll();
  Record r;
  const bool ok = decode(d, &r);
  crypto_wipe(d.data(), size_t(d.size()));
  if (!ok || r.uid != uid)
    return std::nullopt;
  return r;
}

QList<LinkKeyStore::Uid> LinkKeyStore::vehicles() const {
  QList<Uid> out;
  if (m_dir.isEmpty())
    return out;
  const QStringList names =
      QDir(m_dir).entryList({QStringLiteral("*.key")}, QDir::Files);
  for (const QString &n : names) {
    const QByteArray hex = n.chopped(4).toLatin1();
    const QByteArray raw = QByteArray::fromHex(hex);
    if (raw.size() != 12 || hex.size() != 24)
      continue;
    Uid u;
    std::memcpy(u.data(), raw.constData(), 12);
    if (meta(u))
      out.append(u);
  }
  return out;
}

bool LinkKeyStore::noteBootCounter(const Uid &uid, uint32_t bootCtr) {
  if (std::optional<Meta> m = meta(uid); m && !m->inFile) {
    if (bootCtr <= m->lastBootCtr)
      return true; // never lowers
    m->lastBootCtr = bootCtr;
    return saveMeta(*m);
  }
  std::optional<Record> r = load(uid);
  if (!r)
    return false;
  if (bootCtr <= r->lastBootCtr)
    return true; // never lowers
  r->lastBootCtr = bootCtr;
  const bool ok = save(*r);
  crypto_wipe(r->key.data(), r->key.size());
  return ok;
}

bool LinkKeyStore::remove(const Uid &uid) {
  if (m_dir.isEmpty())
    return true;
  const QString p = pathFor(uid);
  {
    QFile f(p);
    if (f.open(QIODevice::ReadWrite)) {
      const QByteArray zeros(int(f.size()), '\0');
      f.write(zeros);
      f.flush();
    }
  }
  return QFile::remove(p) || !QFileInfo::exists(p);
}

QString LinkKeyStore::keyIdText(uint32_t keyId) {
  return QStringLiteral("%1-%2")
      .arg(keyId >> 16, 4, 16, QLatin1Char('0'))
      .arg(keyId & 0xFFFF, 4, 16, QLatin1Char('0'))
      .toUpper();
}

QString LinkKeyStore::fingerprint(uint32_t keyId, const Uid &uid) {
  uint8_t in[4 + 12];
  put32(in, keyId);
  std::memcpy(in + 4, uid.data(), 12);
  uint8_t h[4];
  crypto_blake2b(h, sizeof h, in, sizeof in);
  return QStringLiteral("%1-%2-%3-%4")
      .arg(QLatin1String(kWords[h[0]]), QLatin1String(kWords[h[1]]),
           QLatin1String(kWords[h[2]]), QLatin1String(kWords[h[3]]));
}

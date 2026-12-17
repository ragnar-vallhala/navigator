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
#include "FwImage.h"

#include <QCryptographicHash>

#ifdef NAVIGATOR_HAS_OPENSSL
#include <openssl/evp.h>
#endif

namespace fwimage {

namespace {
uint32_t le16(const QByteArray &b, int off) {
  return uint32_t(uint8_t(b[off])) | (uint32_t(uint8_t(b[off + 1])) << 8);
}
uint32_t le32(const QByteArray &b, int off) {
  return uint32_t(uint8_t(b[off])) | (uint32_t(uint8_t(b[off + 1])) << 8) |
         (uint32_t(uint8_t(b[off + 2])) << 16) |
         (uint32_t(uint8_t(b[off + 3])) << 24);
}
} // namespace

Header parseHeader(const QByteArray &image) {
  Header h;
  if (image.size() >= 4 && le32(image, 0) == kMagicV1)
    h.oldFormat = true;
  if (image.size() < kHeaderSize || le32(image, 0) != kMagic)
    return h;
  h.version = le32(image, 4);
  h.length = le32(image, 8);
  h.imageType = int(le16(image, 0x0C));
  h.boardId = int(le16(image, 0x0E));
  h.digest = image.mid(0x10, 32);
  h.signature = image.mid(0x30, 64);
  h.ok = true;
  return h;
}

QByteArray computeDigest(const QByteArray &image, const Header &h) {
  if (!h.ok || qint64(kHeaderSize) + h.length > image.size())
    return {};
  QCryptographicHash sha(QCryptographicHash::Sha256);
  sha.addData(QByteArrayView(image.constData(), kSignedPrefix));
  sha.addData(QByteArrayView(image.constData() + kHeaderSize, h.length));
  return sha.result();
}

QString boardName(int id) {
  switch (id) {
  case 1:
    return QStringLiteral("Nucleo F401RE");
  case 2:
    return QStringLiteral("Navix SM");
  default:
    return QStringLiteral("board %1").arg(id);
  }
}

QString imageTypeName(int type) {
  switch (type) {
  case kTypeStage2:
    return QStringLiteral("loader stage 2");
  case kTypeApp:
    return QStringLiteral("application");
  default:
    return QStringLiteral("unknown type %1").arg(type);
  }
}

QByteArray keyFingerprint(const QByteArray &publicKey) {
  return QCryptographicHash::hash(publicKey, QCryptographicHash::Sha256)
      .left(8);
}

bool signatureBackendAvailable() {
#ifdef NAVIGATOR_HAS_OPENSSL
  return true;
#else
  return false;
#endif
}

SigState verifySignature(const QByteArray &digest, const QByteArray &signature,
                         const QByteArray &publicKey) {
#ifdef NAVIGATOR_HAS_OPENSSL
  if (digest.size() != 32 || signature.size() != 64 || publicKey.size() != 32)
    return SigState::NotChecked;
  EVP_PKEY *pk = EVP_PKEY_new_raw_public_key(
      EVP_PKEY_ED25519, nullptr,
      reinterpret_cast<const unsigned char *>(publicKey.constData()), 32);
  if (!pk)
    return SigState::NotChecked;
  EVP_MD_CTX *ctx = EVP_MD_CTX_new();
  SigState out = SigState::NotChecked;
  if (ctx && EVP_DigestVerifyInit(ctx, nullptr, nullptr, nullptr, pk) == 1) {
    const int r = EVP_DigestVerify(
        ctx, reinterpret_cast<const unsigned char *>(signature.constData()), 64,
        reinterpret_cast<const unsigned char *>(digest.constData()), 32);
    out = r == 1 ? SigState::Valid : SigState::Invalid;
  }
  EVP_MD_CTX_free(ctx);
  EVP_PKEY_free(pk);
  return out;
#else
  Q_UNUSED(digest);
  Q_UNUSED(signature);
  Q_UNUSED(publicKey);
  return SigState::NotChecked;
#endif
}

Result checkImage(const QByteArray &image, const KeySource *key,
                  const BoardFacts &board) {
  Result r;
  r.header = parseHeader(image);
  auto add = [&r](const QString &t, Level l, const QString &d) {
    r.checks.append({t, l, d});
    if (l == Level::Fail)
      r.canFlash = false;
  };
  const QString kStructure = QStringLiteral("Structure and length");

  if (!r.header.ok) {
    add(kStructure, Level::Fail,
        r.header.oldFormat
            ? QStringLiteral("an old-format image (v1 header); the current "
                             "loader refuses it, so build it again with the "
                             "current signer")
        : image.size() < kHeaderSize
            ? QStringLiteral("shorter than the 512-byte header")
            : QStringLiteral("not a NavHAL image (wrong magic)"));
    return r;
  }
  const qint64 need = qint64(kHeaderSize) + r.header.length;
  if (need > image.size()) {
    add(kStructure, Level::Fail,
        QStringLiteral("the header says %1 bytes of body but the file has %2")
            .arg(r.header.length)
            .arg(image.size() - kHeaderSize));
    return r;
  }
  if (board.maxBody && r.header.length > board.maxBody) {
    add(kStructure, Level::Fail,
        QStringLiteral("%1 bytes of body will not fit the board's %2")
            .arg(r.header.length)
            .arg(board.maxBody));
    return r;
  }
  add(kStructure, Level::Pass,
      QStringLiteral("%1 bytes of body").arg(r.header.length));

  const QByteArray digest = computeDigest(image, r.header);
  if (digest == r.header.digest) {
    add(QStringLiteral("Digest"), Level::Pass,
        QStringLiteral("SHA-256 matches"));
  } else {
    add(QStringLiteral("Digest"), Level::Fail,
        QStringLiteral("the body does not match its digest (damaged file)"));
    return r;
  }

  const QByteArray pub = key ? key->publicKey() : QByteArray();
  if (pub.isEmpty() || !signatureBackendAvailable()) {
    add(QStringLiteral("Signature (this computer)"), Level::Info,
        pub.isEmpty()
            ? QStringLiteral("no public key chosen; the board will check")
            : QStringLiteral("this build cannot check it; the board will"));
  } else {
    const SigState s =
        verifySignature(r.header.digest, r.header.signature, pub);
    if (s == SigState::Valid)
      add(QStringLiteral("Signature (this computer)"), Level::Pass,
          QStringLiteral("Ed25519 valid, key %1")
              .arg(QString::fromLatin1(keyFingerprint(pub).toHex())));
    else
      add(QStringLiteral("Signature (this computer)"), Level::Fail,
          QStringLiteral("not signed by key %1")
              .arg(QString::fromLatin1(keyFingerprint(pub).toHex())));
  }

  if (!board.known) {
    add(QStringLiteral("Matches this board"), Level::Info,
        QStringLiteral("no board has answered yet"));
    return r;
  }

  // What the image is, against what this loader writes: stage 1 writes
  // stage-2, stage 2 writes the application. The device reports a mismatch only
  // as "does not verify", so say it here, in words.
  if (board.stage) {
    const int want = board.stage == 1 ? kTypeStage2 : kTypeApp;
    if (r.header.imageType == want)
      add(QStringLiteral("Image type"), Level::Pass,
          QStringLiteral("%1, which loader %2 writes")
              .arg(imageTypeName(want))
              .arg(board.stage));
    else
      add(QStringLiteral("Image type"), Level::Fail,
          QStringLiteral("this is a %1, but loader %2 writes the %3")
              .arg(imageTypeName(r.header.imageType))
              .arg(board.stage)
              .arg(imageTypeName(want)));
  }
  if (board.boardId) {
    if (r.header.boardId == board.boardId)
      add(QStringLiteral("For this board"), Level::Pass,
          boardName(board.boardId));
    else
      add(QStringLiteral("For this board"), Level::Fail,
          QStringLiteral("built for %1, but this board is %2")
              .arg(boardName(r.header.boardId), boardName(board.boardId)));
  }

  if (!board.keyFp.isEmpty() && !pub.isEmpty()) {
    if (keyFingerprint(pub) == board.keyFp)
      add(QStringLiteral("Matches this board"), Level::Pass,
          QStringLiteral("key fingerprint agrees"));
    else
      add(QStringLiteral("Matches this board"), Level::Fail,
          QStringLiteral("the board trusts a different key (%1)")
              .arg(QString::fromLatin1(board.keyFp.toHex())));
  } else {
    add(QStringLiteral("Matches this board"), Level::Info,
        QStringLiteral("the board did not report a key to compare"));
  }

  const uint32_t v = r.header.version;
  if (v < board.floor)
    add(QStringLiteral("Version"), Level::Fail,
        QStringLiteral(
            "%1 is below the rollback floor %2; the board will refuse it")
            .arg(v)
            .arg(board.floor));
  else if (board.installed && v < board.installed)
    add(QStringLiteral("Version"), Level::Warn,
        QStringLiteral(
            "%1 is older than the installed %2 (still above the floor %3)")
            .arg(v)
            .arg(board.installed)
            .arg(board.floor));
  else if (board.installed && v == board.installed)
    add(QStringLiteral("Version"), Level::Warn,
        QStringLiteral("%1 is already installed").arg(v));
  else
    add(QStringLiteral("Version"), Level::Pass,
        board.installed
            ? QStringLiteral(
                  "%1 is above the floor %2 and newer than installed %3")
                  .arg(v)
                  .arg(board.floor)
                  .arg(board.installed)
            : QStringLiteral("%1 is above the floor %2")
                  .arg(v)
                  .arg(board.floor));
  return r;
}

} // namespace fwimage

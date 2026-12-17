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
// NavHAL's shared boot vectors (tests/data/boot, copied from NavHAL
// tests/vectors/boot) run through Navigator's frame encoder, reply parser,
// INFO/STATUS readers and signed-image checks, so the two sides cannot drift.
#include "BootFrame.h"
#include "BootUploader.h"
#include "FwImage.h"

#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QtTest>

using namespace bootproto;

#ifndef BOOT_VECTOR_DIR
#error "BOOT_VECTOR_DIR must point at tests/data/boot"
#endif

namespace {

QByteArray readFile(const QString &name) {
  QFile f(QString(BOOT_VECTOR_DIR) + "/" + name);
  return f.open(QIODevice::ReadOnly) ? f.readAll() : QByteArray();
}

QJsonObject vectors() {
  return QJsonDocument::fromJson(readFile("vectors.json")).object();
}

QByteArray hex(const QJsonObject &o, const char *key) {
  return QByteArray::fromHex(o.value(key).toString().toLatin1());
}

// Answers one scripted reply to whatever is written, in order.
class Scripted : public BootTransport {
public:
  explicit Scripted(QList<QByteArray> replies)
      : m_replies(std::move(replies)) {}
  bool write(const QByteArray &b) override {
    sent << b;
    return true;
  }
  QByteArray readSome(int) override {
    return m_replies.isEmpty() ? QByteArray() : m_replies.takeFirst();
  }
  void discardInput() override {}
  QList<QByteArray> sent;

private:
  QList<QByteArray> m_replies;
};

} // namespace

class TstBootVectors : public QObject {
  Q_OBJECT
private slots:
  void vectorsLoad() {
    QVERIFY(!vectors().isEmpty());
    QCOMPARE(readFile("test_pubkey.bin").size(), 32);
  }

  void crcCheckValue() {
    const QJsonObject c = vectors().value("crc32_mpeg2").toObject();
    QCOMPARE(crc32(c.value("check_input_ascii").toString().toLatin1()),
             c.value("check_value").toString().mid(2).toUInt(nullptr, 16));
  }

  void requestFramesMatch() {
    const QJsonObject r = vectors().value("request_frames").toObject();
    QCOMPARE(encodeFrame(kCmdInfo), hex(r, "info"));
    QCOMPARE(encodeFrame(kCmdStatus), hex(r, "status"));
    QCOMPARE(encodeFrame(kCmdErase), hex(r, "erase"));
    QCOMPARE(encodeFrame(kCmdVerify), hex(r, "verify"));
    QCOMPARE(encodeFrame(kCmdRun), hex(r, "run"));
    QByteArray w(4, 0); // offset 0
    w.append(QByteArray::fromHex("01020304"));
    QCOMPARE(encodeFrame(kCmdWrite, w), hex(r, "write_off0_4bytes"));
  }

  void replyFramesParse() {
    const QJsonObject r = vectors().value("reply_frames").toObject();
    DialectAuto d;
    Reply a;
    QVERIFY(d.parseReply(hex(r, "write_ack_next_off_8"), &a));
    QVERIFY(a.ack);
    QCOMPARE(int(a.cmd), int(kCmdWrite));
    QCOMPARE(a.data, QByteArray::fromHex("08000000"));

    Reply n;
    QVERIFY(d.parseReply(hex(r, "write_nak_order"), &n));
    QVERIFY(!n.ack);
    QCOMPARE(int(n.code), int(kErrOrder));

    Reply v;
    QVERIFY(d.parseReply(hex(r, "verify_nak"), &v));
    QVERIFY(!v.ack);
    QCOMPARE(int(v.cmd), int(kCmdVerify));
    QCOMPARE(int(v.code), 6);

    // Our own encoder reproduces the board's frames byte for byte.
    QCOMPARE(encodeReplyV2('K', 0, kCmdWrite, QByteArray::fromHex("08000000")),
             hex(r, "write_ack_next_off_8"));
    QCOMPARE(encodeReplyV2('N', kErrOrder, kCmdWrite, {}),
             hex(r, "write_nak_order"));

    // A corrupted byte is refused, not misread.
    QByteArray bad = hex(r, "write_ack_next_off_8");
    bad[bad.size() - 1] = char(bad[bad.size() - 1] ^ 0x01);
    Reply x;
    QVERIFY(!d.parseReply(bad, &x));
  }

  void infoReplyReadsEveryField() {
    const QJsonObject v = vectors();
    const QJsonObject e = v.value("info_example").toObject();
    Scripted t({hex(v.value("reply_frames").toObject(), "info_ack")});
    DialectAuto d;
    BootUploader u(t, d, Timeouts{});
    BoardInfo i;
    const Outcome o = u.probe(&i);
    QVERIFY2(o.ok, qPrintable(o.message));
    QCOMPARE(t.sent.value(0),
             hex(v.value("request_frames").toObject(), "info"));
    QCOMPARE(i.protocol, 2);
    QVERIFY(i.detailed);
    QCOMPARE(i.stage, e.value("stage").toInt());
    QCOMPARE(i.imageState, e.value("image_state").toInt());
    QCOMPARE(i.boardId, e.value("board_id").toInt());
    QCOMPARE(i.targetBase, quint32(e.value("target_base").toDouble()));
    QCOMPARE(i.targetSize, quint32(e.value("target_size").toDouble()));
    QCOMPARE(i.maxBody, quint32(e.value("target_max_body").toDouble()));
    QCOMPARE(i.loaderVersion, quint32(e.value("loader_version").toDouble()));
    QCOMPARE(i.installed, quint32(e.value("installed_version").toDouble()));
    QCOMPARE(i.floor, quint32(e.value("floor").toDouble()));
    QCOMPARE(i.keyFp.toHex(), e.value("key_fp").toString().toLatin1());
    QCOMPARE(i.maxChunk, e.value("max_chunk").toInt());
  }

  void statusReplyReadsEveryField() {
    const QJsonObject v = vectors();
    const QJsonObject e = v.value("status_example").toObject();
    Scripted t({hex(v.value("reply_frames").toObject(), "status_writing")});
    DialectAuto d;
    BootUploader u(t, d, Timeouts{});
    LoaderStatus s;
    const Outcome o = u.status(&s);
    QVERIFY2(o.ok, qPrintable(o.message));
    QCOMPARE(t.sent.value(0),
             hex(v.value("request_frames").toObject(), "status"));
    QCOMPARE(s.state, e.value("state").toInt());
    QCOMPARE(s.nextOff, quint32(e.value("next_off").toDouble()));
    QCOMPARE(s.crc, quint32(e.value("crc_so_far").toDouble()));
  }

  void v1ReplyIsStillRead() {
    DialectAuto d;
    Reply r;
    QVERIFY(d.parseReply(hex(vectors(), "v1_reply_example"), &r));
    QVERIFY(r.ack);
    QCOMPARE(int(r.code), 1);
    QVERIFY(!r.framed);
  }

  void publicKeyFingerprintMatches() {
    QCOMPARE(fwimage::keyFingerprint(readFile("test_pubkey.bin")).toHex(),
             vectors().value("public_key_fingerprint").toString().toLatin1());
  }

  void everyImageParsesAndDigestsAsListed() {
    const QJsonArray imgs = vectors().value("images").toArray();
    QVERIFY(imgs.size() >= 3);
    for (const QJsonValue &iv : imgs) {
      const QJsonObject o = iv.toObject();
      const QString file = o.value("file").toString();
      const QByteArray img = readFile(file);
      QVERIFY2(!img.isEmpty(), qPrintable(file));
      const fwimage::Header h = fwimage::parseHeader(img);
      QVERIFY2(h.ok, qPrintable(file));
      QVERIFY2(!h.oldFormat, qPrintable(file));
      QCOMPARE(int(h.version), o.value("version").toInt());
      QCOMPARE(int(h.length), o.value("body_length").toInt());
      QCOMPARE(h.imageType, o.value("image_type").toInt());
      QCOMPARE(h.boardId, o.value("board_id").toInt());
      QCOMPARE(h.digest.toHex(), o.value("digest").toString().toLatin1());
      QCOMPARE(h.signature.toHex(), o.value("signature").toString().toLatin1());
      QCOMPARE(img.size(), fwimage::kHeaderSize + int(h.length));
      // The digest is SHA-256 over the first 16 header bytes and the body.
      QCOMPARE(fwimage::computeDigest(img, h).toHex(),
               o.value("digest").toString().toLatin1());
    }
  }

#ifdef NAVIGATOR_HAS_OPENSSL
  void signaturesVerifyUnderTheTestKey() {
    const QByteArray key = readFile("test_pubkey.bin");
    for (const QJsonValue &iv : vectors().value("images").toArray()) {
      const QJsonObject o = iv.toObject();
      const QByteArray img = readFile(o.value("file").toString());
      const fwimage::Header h = fwimage::parseHeader(img);
      QCOMPARE(int(fwimage::verifySignature(h.digest, h.signature, key)),
               int(fwimage::SigState::Valid));
    }
  }
  void aChangedBodyByteBreaksTheDigest() {
    QByteArray img = readFile("app_navixsm_v7.img");
    const fwimage::Header h = fwimage::parseHeader(img);
    img[fwimage::kHeaderSize + 10] =
        char(img[fwimage::kHeaderSize + 10] ^ 0x01);
    QVERIFY(fwimage::computeDigest(img, h) != h.digest);
  }
#endif

  void aWholeImageIsAcceptedForItsBoard() {
    const QJsonObject e = vectors().value("info_example").toObject();
    fwimage::BoardFacts b;
    b.known = true;
    b.floor = quint32(e.value("floor").toDouble());
    b.installed = quint32(e.value("installed_version").toDouble());
    b.maxBody = quint32(e.value("target_max_body").toDouble());
    b.stage = 2;
    b.boardId = e.value("board_id").toInt();
    b.keyFp = QByteArray::fromHex(e.value("key_fp").toString().toLatin1());
    fwimage::FixedKey key(readFile("test_pubkey.bin"), "file test_pubkey.bin");
    const fwimage::Result ok =
        fwimage::checkImage(readFile("app_navixsm_v7.img"), &key, b);
    for (const fwimage::Check &c : ok.checks)
      QVERIFY2(c.level != fwimage::Level::Fail,
               qPrintable(c.title + ": " + c.detail));
    QVERIFY(ok.canFlash);
    // The same image built for another board is refused for this one.
    const fwimage::Result other =
        fwimage::checkImage(readFile("app_nucleo_v7.img"), &key, b);
    QVERIFY(!other.canFlash);
  }
};

QTEST_MAIN(TstBootVectors)
#include "tst_boot_vectors.moc"

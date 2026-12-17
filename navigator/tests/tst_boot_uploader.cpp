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
// The firmware uploader against a simulated NavHAL loader: frame bytes, an
// upload end to end, the faults a link really has, and the checks run on a
// signed image before anything is sent.
//
// The CRC and frame values below were computed independently (a few lines of
// Python from the spec's CRC-32/MPEG-2 definition). They are stand-ins until
// NavHAL publishes its shared conformance vectors; swap them in then.
//
// Signed images in these tests use a throwaway Ed25519 key made in memory for
// each run. It is not a NAVRobotec key and signs nothing but test data.
#include "BootFrame.h"
#include "BootUploader.h"
#include "FakeBootLoader.h"
#include "FwImage.h"

#include <QtTest>

using namespace bootproto;
using namespace fakeboot;

namespace {

const fwimage::Check *find(const fwimage::Result &r, const QString &title) {
  for (const auto &c : r.checks)
    if (c.title == title)
      return &c;
  return nullptr;
}

} // namespace

class TstBootUploader : public QObject {
  Q_OBJECT
private slots:
  void crcCheckValue() {
    QCOMPARE(crc32(QByteArray("123456789")), 0x0376E6E7u);
  }
  void infoFrameBytes() {
    QCOMPARE(encodeFrame(kCmdInfo).toHex(), QByteArray("4e4849"
                                                       "0000"
                                                       "7f9452ce"));
  }
  void writeFrameBytes() {
    const QByteArray p = QByteArray::fromHex("10000000"
                                             "01020304");
    QCOMPARE(encodeFrame(kCmdWrite, p).toHex(), QByteArray("4e4857"
                                                           "0800"
                                                           "10000000"
                                                           "01020304"
                                                           "137fc708"));
  }
  void v1ReplyParsing() {
    DialectAuto d;
    Reply r;
    QVERIFY(d.parseReply(QByteArray("K\x01", 2), &r));
    QVERIFY(r.ack);
    QCOMPARE(int(r.code), 1);
    QVERIFY(d.parseReply(QByteArray("N\x06", 2), &r));
    QVERIFY(!r.ack);
    QCOMPARE(int(r.code), 6);
    QVERIFY(!d.parseReply(QByteArray("X\x00", 2), &r));
    QCOMPARE(d.replyBytesNeeded(QByteArray("K")), 1);
    QCOMPARE(d.replyBytesNeeded(QByteArray("K\x01", 2)), 0);
  }
  void probeReadsProtocol() {
    FakeLoader l;
    DialectAuto d;
    BootUploader u(l, d, quick());
    BoardInfo info;
    QVERIFY(u.probe(&info).ok);
    QCOMPARE(info.protocol, 1);
  }
  void probeSilence() {
    class Deaf : public BootTransport {
    public:
      bool write(const QByteArray &) override { return true; }
      QByteArray readSome(int) override { return {}; }
      void discardInput() override {}
    } deaf;
    DialectAuto d;
    BootUploader u(deaf, d, quick());
    const Outcome o = u.probe();
    QVERIFY(!o.ok);
    QVERIFY(o.timedOut);
    QVERIFY(o.message.contains("did not answer"));
  }
  void uploadEndToEnd() {
    FakeLoader l;
    DialectAuto d;
    BootUploader u(l, d, quick());
    const QByteArray img =
        patterned(1000); // not a multiple of 256 or of 4... of 4 yes
    quint32 last = 0, total = 0;
    const Outcome o = u.flash(
        img,
        [&](Step s, quint32 done, quint32 t) {
          if (s == Step::Write) {
            QVERIFY(done > last);
            last = done;
            total = t;
          }
        },
        nullptr);
    QVERIFY2(o.ok, qPrintable(o.message));
    QCOMPARE(l.flash, img);
    QCOMPARE(last, total);
    QCOMPARE(l.writes, 4); // 256 + 256 + 256 + 232
    QVERIFY(!l.running);   // flash() does not run; the page asks first
    QVERIFY(u.run().ok);
    QVERIFY(l.running);
  }
  void shortTailIsPaddedToAWord() {
    FakeLoader l;
    DialectAuto d;
    BootUploader u(l, d, quick());
    const QByteArray img = patterned(258); // tail of 2 bytes
    QVERIFY(u.flash(img, nullptr, nullptr).ok);
    QCOMPARE(l.flash.size(), 260);
    QCOMPARE(l.flash.left(258), img);
    QCOMPARE(uint8_t(l.flash[258]), uint8_t(0xFF));
    QCOMPARE(uint8_t(l.flash[259]), uint8_t(0xFF));
  }
  void damagedFrameIsSentAgain() {
    FakeLoader l;
    l.corruptWriteNo = 2;
    DialectAuto d;
    BootUploader u(l, d, quick());
    const QByteArray img = patterned(768);
    const Outcome o = u.flash(img, nullptr, nullptr);
    QVERIFY2(o.ok, qPrintable(o.message));
    QCOMPARE(l.flash, img);
  }
  void lostReplyOnAWriteStopsAndSaysStartAgain() {
    FakeLoader l;
    l.dropReplyAtWrite = 2;
    DialectAuto d;
    BootUploader u(l, d, quick());
    const Outcome o = u.flash(patterned(768), nullptr, nullptr);
    QVERIFY(!o.ok);
    QVERIFY(o.timedOut);
    QCOMPARE(int(o.step), int(Step::Write));
    QVERIFY(o.message.contains("start again"));
  }
  void writeBeforeEraseIsRefused() {
    FakeLoader l;
    DialectAuto d;
    BootUploader u(l, d, quick());
    const Outcome o = u.write(patterned(256), 0, nullptr, nullptr);
    QVERIFY(!o.ok);
    QCOMPARE(o.code, int(kErrNotErased));
    QVERIFY(o.message.contains("before it was erased"));
  }
  void cancelStopsBetweenChunks() {
    FakeLoader l;
    DialectAuto d;
    BootUploader u(l, d, quick());
    int seen = 0;
    const Outcome o = u.flash(
        patterned(2048),
        [&](Step s, quint32, quint32) {
          if (s == Step::Write)
            ++seen;
        },
        [&] { return seen >= 3; });
    QVERIFY(!o.ok);
    QCOMPARE(o.message, QString("Cancelled"));
    QCOMPARE(l.writes, 3);
  }
  void boardsVerifyIsTheLastWord() {
    FakeLoader l;
    l.verifyResult = kErrVerify;
    DialectAuto d;
    BootUploader u(l, d, quick());
    const Outcome o = u.flash(patterned(512), nullptr, nullptr);
    QVERIFY(!o.ok);
    QCOMPARE(int(o.step), int(Step::Verify));
    QCOMPARE(o.code, int(kErrVerify));
    QVERIFY(!l.running);
  }
  // ---- protocol v2 ----
  void statusFrameBytes() {
    QCOMPARE(encodeFrame(kCmdStatus).toHex(), QByteArray("4e4853"
                                                         "0000"
                                                         "3961acde"));
  }
  void v2ReplyFraming() {
    DialectAuto d;
    Reply r;
    const QByteArray wire =
        encodeReplyV2(kAck, 2, kCmdInfo, QByteArray::fromHex("0102"));
    QCOMPARE(wire.left(9).toHex(), QByteArray("4e48"
                                              "4b"
                                              "02"
                                              "49"
                                              "0200"
                                              "0102"));
    QCOMPARE(d.replyBytesNeeded(wire.left(1)), 1);
    QCOMPARE(d.replyBytesNeeded(wire.left(5)), 2);
    QCOMPARE(d.replyBytesNeeded(wire.left(8)), wire.size() - 8);
    QCOMPARE(d.replyBytesNeeded(wire), 0);
    QVERIFY(d.parseReply(wire, &r));
    QVERIFY(r.ack && r.framed);
    QCOMPARE(int(r.code), 2);
    QCOMPARE(int(r.cmd), int(kCmdInfo));
    QCOMPARE(r.data.toHex(), QByteArray("0102"));
    QByteArray bad = wire;
    bad[bad.size() - 1] = char(bad[bad.size() - 1] ^ 1);
    QVERIFY(!d.parseReply(bad, &r));
    // A v1 reply is still read by the same dialect.
    QVERIFY(d.parseReply(QByteArray("N\x06", 2), &r));
    QVERIFY(!r.framed && !r.ack && r.code == 6);
  }
  void v2InfoReadByOffsets() {
    FakeLoader l;
    l.v2 = true;
    l.infoProtocol = 2;
    DialectAuto d;
    BootUploader u(l, d, quick());
    BoardInfo i;
    QVERIFY(u.probe(&i).ok);
    QVERIFY(i.detailed);
    QCOMPARE(i.protocol, 2);
    QCOMPARE(i.stage, 2);
    QCOMPARE(i.imageState, 1);
    QCOMPARE(i.boardId, 2);
    QCOMPARE(i.targetBase, 0x08020000u);
    QCOMPARE(i.targetSize, 0x60000u);
    QCOMPARE(i.maxBody, 0x5FE00u);
    QCOMPARE(i.loaderVersion, 5u);
    QCOMPARE(i.installed, 11u);
    QCOMPARE(i.floor, 12u);
    QCOMPARE(i.keyFp.toHex(), QByteArray("9f3a51c277d0e418"));
    QCOMPARE(i.maxChunk, 256);
  }
  void v1InfoIsNotDetailed() {
    FakeLoader l;
    DialectAuto d;
    BootUploader u(l, d, quick());
    BoardInfo i;
    QVERIFY(u.probe(&i).ok);
    QVERIFY(!i.detailed);
    QCOMPARE(i.protocol, 1);
  }
  void v2UploadEndToEnd() {
    FakeLoader l;
    l.v2 = true;
    l.infoProtocol = 2;
    DialectAuto d;
    BootUploader u(l, d, quick());
    QVERIFY(u.probe().ok);
    const QByteArray img = patterned(1000);
    const Outcome o = u.flash(img, nullptr, nullptr);
    QVERIFY2(o.ok, qPrintable(o.message));
    QCOMPARE(l.flash, img);
  }
  void v2LostReplyIsRecovered() {
    FakeLoader l;
    l.v2 = true;
    l.infoProtocol = 2;
    l.dropReplyAtWrite = 2;
    DialectAuto d;
    BootUploader u(l, d, quick());
    QVERIFY(u.probe().ok);
    const QByteArray img = patterned(1024);
    const Outcome o = u.flash(img, nullptr, nullptr);
    QVERIFY2(o.ok, qPrintable(o.message));
    QCOMPARE(l.flash, img); // chunk 2 was written once, not twice
  }
  void v2LostReplyOnThePaddedFinalChunkIsRecovered() {
    FakeLoader l;
    l.v2 = true;
    l.infoProtocol = 2;
    l.dropReplyAtWrite =
        4; // 770 bytes: chunks of 256, 256, 256 and 2 (padded to 4)
    DialectAuto d;
    BootUploader u(l, d, quick());
    QVERIFY(u.probe().ok);
    const QByteArray img = patterned(770);
    const Outcome o = u.flash(img, nullptr, nullptr);
    QVERIFY2(o.ok, qPrintable(o.message));
    QCOMPARE(l.flash.size(), 772);
    QCOMPARE(l.flash.left(770), img);
    QCOMPARE(l.writes, 4); // the final chunk was written once
  }
  void v2ResumeWhenOnlyThePaddingIsLeft() {
    FakeLoader l;
    l.v2 = true;
    l.infoProtocol = 2;
    DialectAuto d;
    BootUploader u(l, d, quick());
    QVERIFY(u.probe().ok);
    const QByteArray img = patterned(770);
    QVERIFY(u.erase().ok);
    QVERIFY(u.write(img, 0, nullptr, nullptr).ok);     // all of it landed
    const Outcome r = u.resume(img, nullptr, nullptr); // nothing left to send
    QVERIFY2(r.ok, qPrintable(r.message));
    QCOMPARE(l.flash.size(), 772);
  }
  void v2ResumeAfterALinkDrop() {
    FakeLoader l;
    l.v2 = true;
    l.infoProtocol = 2;
    DialectAuto d;
    const QByteArray img = patterned(2048);
    {
      BootUploader u(l, d, quick());
      QVERIFY(u.probe().ok);
      int seen = 0;
      const Outcome o = u.flash(
          img,
          [&](Step s, quint32, quint32) {
            if (s == Step::Write)
              ++seen;
          },
          [&] { return seen >= 3; });
      QVERIFY(!o.ok);
      QCOMPARE(l.flash.size(), 768);
    }
    BootUploader again(l, d, quick()); // a new session on the same loader
    QVERIFY(again.probe().ok);
    quint32 firstAfterResume = 0;
    const Outcome r = again.resume(
        img,
        [&](Step s, quint32 done, quint32) {
          if (s == Step::Write && !firstAfterResume)
            firstAfterResume = done;
        },
        nullptr);
    QVERIFY2(r.ok, qPrintable(r.message));
    QCOMPARE(firstAfterResume, 1024u); // continued from 768, not from 0
    QCOMPARE(l.flash, img);
  }
  void v2ResumeRefusedWhenThePrefixDiffers() {
    FakeLoader l;
    l.v2 = true;
    l.infoProtocol = 2;
    DialectAuto d;
    const QByteArray img = patterned(2048);
    BootUploader u(l, d, quick());
    QVERIFY(u.probe().ok);
    QVERIFY(u.erase().ok);
    QVERIFY(u.write(img.left(512), 0, nullptr, nullptr).ok);
    QByteArray other = img;
    other[10] = char(other[10] ^ 0x55);
    const Outcome r = u.resume(other, nullptr, nullptr);
    QVERIFY(!r.ok);
    QVERIFY(r.needErase);
    QVERIFY(r.message.contains("not the start of this image"));
  }
  void v2ResumeRefusedAfterAPowerCycle() {
    FakeLoader l;
    l.v2 = true;
    l.infoProtocol = 2;
    DialectAuto d;
    BootUploader u(l, d, quick());
    QVERIFY(u.probe().ok);
    QVERIFY(u.erase().ok);
    QVERIFY(u.write(patterned(512), 0, nullptr, nullptr).ok);
    l.powerCycle();
    const Outcome r = u.resume(patterned(2048), nullptr, nullptr);
    QVERIFY(!r.ok);
    QVERIFY(r.needErase);
  }
  void v1CannotResume() {
    FakeLoader l;
    DialectAuto d;
    BootUploader u(l, d, quick());
    QVERIFY(u.probe().ok);
    const Outcome r = u.resume(patterned(512), nullptr, nullptr);
    QVERIFY(!r.ok);
    QVERIFY(r.needErase);
  }
  void everyNakCodeHasWords() {
    for (int c = 0; c <= 0x0B; ++c)
      QVERIFY(!errorText(uint8_t(c)).isEmpty());
    QVERIFY(errorText(0x77).contains("0x77"));
  }

  // ---- image checks ----
  void notAnImage() {
    const auto r = fwimage::checkImage(QByteArray(100, 'x'), nullptr, {});
    QVERIFY(!r.canFlash);
    QCOMPARE(int(r.checks[0].level), int(fwimage::Level::Fail));
    const auto r2 = fwimage::checkImage(QByteArray(600, 'x'), nullptr, {});
    QVERIFY(r2.checks[0].detail.contains("magic"));
  }
  void truncatedBody() {
#ifdef NAVIGATOR_HAS_OPENSSL
    Throwaway k;
    QByteArray img = signedImage(k, 5, 1000);
    img.chop(10);
    const auto r = fwimage::checkImage(img, nullptr, {});
    QVERIFY(!r.canFlash);
    QVERIFY(r.checks[0].detail.contains("the file has"));
#else
    QSKIP("no OpenSSL in this build");
#endif
  }
  void goodImageAgainstItsBoard() {
#ifdef NAVIGATOR_HAS_OPENSSL
    Throwaway k;
    fwimage::FixedKey key(k.pub, "test key");
    const QByteArray img = signedImage(k, 13, 2000);
    fwimage::BoardFacts b;
    b.known = true;
    b.floor = 12;
    b.installed = 11;
    b.keyFp = fwimage::keyFingerprint(k.pub);
    b.stage = 2;
    b.boardId = 2;
    const auto r = fwimage::checkImage(img, &key, b);
    QVERIFY(r.canFlash);
    for (const auto &c : r.checks)
      QCOMPARE(int(c.level), int(fwimage::Level::Pass));
    QCOMPARE(r.checks.size(), 7);
#else
    QSKIP("no OpenSSL in this build");
#endif
  }
  void damagedBodyFailsTheDigest() {
#ifdef NAVIGATOR_HAS_OPENSSL
    Throwaway k;
    QByteArray img = signedImage(k, 13, 2000);
    img[fwimage::kHeaderSize + 7] = char(img[fwimage::kHeaderSize + 7] ^ 1);
    const auto r = fwimage::checkImage(img, nullptr, {});
    QVERIFY(!r.canFlash);
    QCOMPARE(int(find(r, "Digest")->level), int(fwimage::Level::Fail));
#else
    QSKIP("no OpenSSL in this build");
#endif
  }
  void imageSignedByAnotherKeyFails() {
#ifdef NAVIGATOR_HAS_OPENSSL
    Throwaway mine, theirs;
    fwimage::FixedKey key(mine.pub, "mine");
    const QByteArray img = signedImage(theirs, 13, 500);
    const auto r = fwimage::checkImage(img, &key, {});
    QVERIFY(!r.canFlash);
    QCOMPARE(int(find(r, "Signature (this computer)")->level),
             int(fwimage::Level::Fail));
#else
    QSKIP("no OpenSSL in this build");
#endif
  }
  void boardTrustingAnotherKeyFails() {
#ifdef NAVIGATOR_HAS_OPENSSL
    Throwaway k, other;
    fwimage::FixedKey key(k.pub, "k");
    fwimage::BoardFacts b;
    b.known = true;
    b.keyFp = fwimage::keyFingerprint(other.pub);
    const auto r = fwimage::checkImage(signedImage(k, 13, 500), &key, b);
    QVERIFY(!r.canFlash);
    QCOMPARE(int(find(r, "Matches this board")->level),
             int(fwimage::Level::Fail));
#else
    QSKIP("no OpenSSL in this build");
#endif
  }
  void belowTheFloorFails() {
#ifdef NAVIGATOR_HAS_OPENSSL
    Throwaway k;
    fwimage::FixedKey key(k.pub, "k");
    fwimage::BoardFacts b;
    b.known = true;
    b.floor = 12;
    b.installed = 13;
    const auto r = fwimage::checkImage(signedImage(k, 10, 500), &key, b);
    QVERIFY(!r.canFlash);
    QVERIFY(find(r, "Version")->detail.contains("below the rollback floor 12"));
#else
    QSKIP("no OpenSSL in this build");
#endif
  }
  void olderThanInstalledOnlyWarns() {
#ifdef NAVIGATOR_HAS_OPENSSL
    Throwaway k;
    fwimage::FixedKey key(k.pub, "k");
    fwimage::BoardFacts b;
    b.known = true;
    b.floor = 5;
    b.installed = 13;
    const auto r = fwimage::checkImage(signedImage(k, 9, 500), &key, b);
    QVERIFY(r.canFlash);
    QCOMPARE(int(find(r, "Version")->level), int(fwimage::Level::Warn));
#else
    QSKIP("no OpenSSL in this build");
#endif
  }
  void tooBigForThePartition() {
#ifdef NAVIGATOR_HAS_OPENSSL
    Throwaway k;
    fwimage::BoardFacts b;
    b.known = true;
    b.maxBody = 1000;
    const auto r = fwimage::checkImage(signedImage(k, 1, 2000), nullptr, b);
    QVERIFY(!r.canFlash);
    QVERIFY(r.checks[0].detail.contains("will not fit"));
#else
    QSKIP("no OpenSSL in this build");
#endif
  }
  void anOldFormatImageIsRefusedWithWords() {
    QByteArray img(1000, 0);
    put32(img, 0, fwimage::kMagicV1);
    const auto r = fwimage::checkImage(img, nullptr, {});
    QVERIFY(!r.canFlash);
    QVERIFY(r.checks[0].detail.contains("old-format"));
  }
  void headerV2FieldsAreReadByOffset() {
#ifdef NAVIGATOR_HAS_OPENSSL
    Throwaway k;
    const QByteArray img =
        signedImage(k, 0x01020304, 100, fwimage::kTypeStage2, 1);
    const auto h = fwimage::parseHeader(img);
    QVERIFY(h.ok);
    QCOMPARE(h.version, 0x01020304u);
    QCOMPARE(h.length, 100u);
    QCOMPARE(h.imageType, 1);
    QCOMPARE(h.boardId, 1);
    QCOMPARE(img.left(4).toHex(), QByteArray("4e484932")); // "NHI2"
    QCOMPARE(h.digest, img.mid(0x10, 32));
    QCOMPARE(h.signature, img.mid(0x30, 64));
#else
    QSKIP("no OpenSSL in this build");
#endif
  }
  void anAppImageIsNotWrittenByLoader1() {
#ifdef NAVIGATOR_HAS_OPENSSL
    Throwaway k;
    fwimage::BoardFacts b;
    b.known = true;
    b.stage = 1; // loader 1 writes stage-2
    const auto r = fwimage::checkImage(signedImage(k, 3, 300), nullptr, b);
    QVERIFY(!r.canFlash);
    QVERIFY(find(r, "Image type")
                ->detail.contains("loader 1 writes the loader stage 2"));
#else
    QSKIP("no OpenSSL in this build");
#endif
  }
  void anImageForAnotherBoardIsRefused() {
#ifdef NAVIGATOR_HAS_OPENSSL
    Throwaway k;
    fwimage::BoardFacts b;
    b.known = true;
    b.boardId = 2; // Navix SM
    const auto r = fwimage::checkImage(
        signedImage(k, 3, 300, fwimage::kTypeApp, 1), nullptr, b);
    QVERIFY(!r.canFlash);
    QVERIFY(
        find(r, "For this board")->detail.contains("built for Nucleo F401RE"));
#else
    QSKIP("no OpenSSL in this build");
#endif
  }
  void aBoardThatDoesNotEnforceAnIdAcceptsAny() {
#ifdef NAVIGATOR_HAS_OPENSSL
    Throwaway k;
    fwimage::BoardFacts b;
    b.known = true;
    b.boardId = 0;
    const auto r = fwimage::checkImage(
        signedImage(k, 3, 300, fwimage::kTypeApp, 1), nullptr, b);
    QVERIFY(r.canFlash);
    QVERIFY(!find(r, "For this board"));
#else
    QSKIP("no OpenSSL in this build");
#endif
  }
  void noKeyMeansTheBoardDecides() {
#ifdef NAVIGATOR_HAS_OPENSSL
    Throwaway k;
    const auto r = fwimage::checkImage(signedImage(k, 1, 300), nullptr, {});
    QVERIFY(r.canFlash);
    QCOMPARE(int(find(r, "Signature (this computer)")->level),
             int(fwimage::Level::Info));
    QCOMPARE(int(find(r, "Matches this board")->level),
             int(fwimage::Level::Info));
#else
    QSKIP("no OpenSSL in this build");
#endif
  }
};

QTEST_APPLESS_MAIN(TstBootUploader)
#include "tst_boot_uploader.moc"

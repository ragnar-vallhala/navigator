/*
 * Copyright 2026 Navigator contributors
 * Licensed under the Apache License, Version 2.0.
 */

// tst_webp_decode — the hillshade overlay is WebP, and Qt reads WebP only
// through its qwebp image plugin, a separate package. This test fails on a
// build host (Linux or Windows CI, a developer machine) that lacks it, and
// checks that PmTilesSource says so when it opens a WebP archive.
//
// The cases that need the plugin SKIP where it is missing (a developer
// machine), unless NAVIGATOR_REQUIRE_WEBP=1, which CI sets so that a runner or
// release image without the plugin fails hard.

#include <QtTest>

#include <QBuffer>
#include <QImage>
#include <QImageReader>
#include <QSignalSpy>
#include <QTimer>
#include <cstring>

#include "PmTilesSource.h"
#include "RangeReader.h"

#ifndef NAV_TEST_DATA_DIR
#error "NAV_TEST_DATA_DIR must name navigator/tests/data"
#endif

namespace {

// An archive header (v3, WebP tiles, plain directories) with an empty root:
// enough for the open to reach the format check.
class OneShotReader : public RangeReader {
public:
  explicit OneShotReader(QByteArray head) : m_head(std::move(head)) {}
  void readHead(RangeDone done) override { answer(0, 16384, std::move(done)); }
  void read(quint64 off, quint64 len, RangeDone done) override {
    answer(off, len, std::move(done));
  }
private:
  void answer(quint64 off, quint64 len, RangeDone done) {
    RangeResult r;
    r.ok = off <= quint64(m_head.size());
    if (r.ok)
      r.data = m_head.mid(int(off), int(len));
    QTimer::singleShot(0, this, [done = std::move(done), r] { done(r); });
  }
  QByteArray m_head;
};

QByteArray webpHeader() {
  QByteArray h(127, 0);
  std::memcpy(h.data(), "PMTiles", 7);
  h[7] = 3;
  auto put64 = [&h](int at, quint64 v) {
    for (int i = 0; i < 8; ++i)
      h[at + i] = char((v >> (8 * i)) & 0xFF);
  };
  put64(8, 127);  // root offset
  put64(16, 1);   // root length
  h[97] = 1;      // directories plain
  h[98] = 1;      // tiles plain
  h[99] = 4;      // webp
  h.append(char(0)); // a one-byte root (an empty directory)
  return h;
}

bool webpRequired() {
  return qEnvironmentVariable("NAVIGATOR_REQUIRE_WEBP") == "1";
}
bool qtHasWebp() {
  return QImageReader::supportedImageFormats().contains("webp");
}

} // namespace

class TstWebpDecode : public QObject {
  Q_OBJECT
private slots:
  void qtListsWebp() {
    if (!qtHasWebp() && !webpRequired())
      QSKIP("Qt has no WebP reader (qt6-image-formats-plugins); "
            "NAVIGATOR_REQUIRE_WEBP=1 makes this a failure");
    QVERIFY2(qtHasWebp(),
             "Qt has no WebP reader: install the Qt image-formats plugins "
             "(Debian qt6-image-formats-plugins, MSYS2 "
             "mingw-w64-ucrt-x86_64-qt6-imageformats)");
  }

  void aRealHillshadeTileDecodes() {
    if (!qtHasWebp() && !webpRequired())
      QSKIP("Qt has no WebP reader (qt6-image-formats-plugins); "
            "NAVIGATOR_REQUIRE_WEBP=1 makes this a failure");
    QFile f(QStringLiteral(NAV_TEST_DATA_DIR
                           "/hillshade/hillshade-z5-x23-y13.webp"));
    QVERIFY(f.open(QIODevice::ReadOnly));
    const QByteArray bytes = f.readAll();
    QCOMPARE(bytes.left(4), QByteArray("RIFF"));
    QCOMPARE(bytes.mid(8, 4), QByteArray("WEBP"));

    QBuffer buf;
    buf.setData(bytes);
    QVERIFY(buf.open(QIODevice::ReadOnly));
    QImageReader reader(&buf);
    QCOMPARE(reader.format(), QByteArray("webp"));
    QImage img = reader.read();
    QVERIFY2(!img.isNull(), qPrintable(reader.errorString()));
    QCOMPARE(img.size(), QSize(518, 518)); // 512 + 3 px edge each side

    // Decoded to real shading, not a blank or a solid fill.
    int lo = 255, hi = 0;
    for (int y = 0; y < img.height(); y += 7)
      for (int x = 0; x < img.width(); x += 7) {
        const int g = qGray(img.pixel(x, y));
        lo = qMin(lo, g);
        hi = qMax(hi, g);
      }
    QVERIFY2(hi - lo > 40,
             qPrintable(QStringLiteral("range %1..%2").arg(lo).arg(hi)));
  }

  void anArchiveOfWebpOpensWhenQtCanDecodeIt() {
    PmTilesSource s(std::make_unique<OneShotReader>(webpHeader()));
    s.setFormatCheck([](const QByteArray &) { return true; });
    QSignalSpy bad(&s, &PmTilesSource::openFailed);
    QSignalSpy ok(&s, &PmTilesSource::opened);
    s.open();
    QTRY_VERIFY(ok.count() + bad.count() == 1);
    // Whatever the stub root yields, a failure is never about the format.
    if (bad.count() == 1)
      QVERIFY(!bad.first().first().toString().contains("WEBP"));
  }

  void withoutTheWebpPluginTheOpenSaysSo() {
    PmTilesSource s(std::make_unique<OneShotReader>(webpHeader()));
    s.setFormatCheck([](const QByteArray &f) { return f != "webp"; });
    QSignalSpy bad(&s, &PmTilesSource::openFailed);
    QSignalSpy tile(&s, &PmTilesSource::tileFailed);
    s.requestTile(0, 0, 0);
    QTRY_COMPARE(bad.count(), 1);
    const QString why = bad.first().first().toString();
    QVERIFY2(why.contains("WEBP") && why.contains("plugin"), qPrintable(why));
    QTRY_COMPARE(tile.count(), 1); // the held request is answered, not lost
  }
};

QTEST_MAIN(TstWebpDecode)
#include "tst_webp_decode.moc"

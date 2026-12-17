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
// The Firmware page against a simulated loader: reading the board, the checks on
// a chosen image, a flash end to end, refusals, and resume after a dropped link.
// Images are signed with a throwaway key made in memory for each run.
#include "FakeBootLoader.h"
#include "FirmwareWidget.h"
#include "Theme.h"

#include <QFile>
#include <QPushButton>
#include <QTemporaryDir>
#include <QtTest>

using namespace fakeboot;

namespace {

struct Rig {
  FakeLoader loader;
  QTemporaryDir dir;
  std::unique_ptr<FirmwareWidget> w;
  int confirmed = 0;
  bool answer = true;

  explicit Rig(bool v2 = true) {
    loader.v2 = v2;
    loader.infoProtocol = v2 ? 2 : 1;
    w = std::make_unique<FirmwareWidget>(
        [this](const QString &,
               QString *) -> std::unique_ptr<bootproto::BootTransport> {
          return std::make_unique<LoaderProxy>(&loader);
        });
    w->setConfirm([this](const QString &) {
      ++confirmed;
      return answer;
    });
  }
  QString write(const QByteArray &img, const QString &name = "app.img") {
    const QString p = dir.filePath(name);
    QFile f(p);
    f.open(QIODevice::WriteOnly);
    f.write(img);
    return p;
  }
  void read() {
    w->readBoard("ttyFAKE0");
    QTRY_VERIFY_WITH_TIMEOUT(w->state() == FirmwareWidget::State::Ready, 5000);
  }
};

} // namespace

class TstFirmwareWidget : public QObject {
  Q_OBJECT
private slots:
  void initTestCase() {
    QCoreApplication::setOrganizationName("navigator-test");
    QCoreApplication::setApplicationName("tst_firmware_widget");
  }

  void readingABoardFillsTheBoardCard() {
    Rig r;
    r.read();
    QCOMPARE(r.w->boardField("Mode"), QString("Update mode (loader 2)"));
    QCOMPARE(r.w->boardField("Installed"), QString("version 11"));
    QCOMPARE(r.w->boardField("Rollback floor"), QString("12"));
    QCOMPARE(r.w->boardField("Signing key"), QString("9f3a51c277d0e418"));
    QCOMPARE(r.w->stepLevel(1), int(fwimage::Level::Pass));
  }

  void anOlderLoaderIsSaidToReportNothing() {
    Rig r(false);
    r.read();
    QVERIFY(r.w->boardField("Mode").contains("older loader"));
    QCOMPARE(r.w->boardField("Installed"),
             QString("not reported by this loader"));
    QCOMPARE(r.w->stepLevel(1), int(fwimage::Level::Warn));
  }

  void silenceMeansNoLoaderAnswered() {
    class Deaf : public bootproto::BootTransport {
    public:
      bool write(const QByteArray &) override { return true; }
      QByteArray readSome(int) override { return {}; }
      void discardInput() override {}
    };
    FirmwareWidget w(
        [](const QString &,
           QString *) -> std::unique_ptr<bootproto::BootTransport> {
          return std::make_unique<Deaf>();
        });
    w.readBoard("ttyFAKE0");
    QTRY_VERIFY_WITH_TIMEOUT(w.bannerVisible(), 6000);
    QVERIFY(w.bannerText().contains("No loader answered"));
    QVERIFY(w.state() == FirmwareWidget::State::Idle);
  }

  void aBoardWithNoApplicationOpensInRecovery() {
    Rig r;
    r.loader.imageStateOverride = 0;
    r.read();
    QVERIFY(r.w->bannerVisible());
    QVERIFY(r.w->bannerText().contains("waiting in update mode"));
    QCOMPARE(r.w->boardField("Installed"), QString("none, or does not verify"));
  }

#ifdef NAVIGATOR_HAS_OPENSSL
  void flashEndToEnd() {
    Rig r;
    Throwaway k;
    r.loader.keyFp = fwimage::keyFingerprint(k.pub);
    r.w->setKeySource(std::make_shared<fwimage::FixedKey>(k.pub, "test key"));
    const QByteArray img = signedImage(k, 13, 4000);
    r.w->loadImageFile(r.write(img));
    r.read();
    QVERIFY(r.w->flashButton()->isEnabled());
    QCOMPARE(r.w->flashButton()->text(), QString("Flash version 13"));
    QVERIFY(r.w->imageCheckText().contains("Ed25519 valid"));
    r.w->flashClicked();
    QCOMPARE(r.confirmed, 1);
    QTRY_VERIFY_WITH_TIMEOUT(r.w->state() == FirmwareWidget::State::Done,
                             10000);
    QCOMPARE(r.loader.flash.left(img.size()), img);
    QVERIFY(r.loader.running);
    QCOMPARE(r.w->progressPercent(), 100);
    QCOMPARE(r.w->stepLevel(3), int(fwimage::Level::Pass));
    QCOMPARE(r.w->stepLevel(5), int(fwimage::Level::Pass));
    QVERIFY(r.w->bannerText().contains("Version 13 is installed"));
  }

  void decliningTheConfirmationTouchesNothing() {
    Rig r;
    r.answer = false;
    Throwaway k;
    r.loader.keyFp = fwimage::keyFingerprint(k.pub);
    r.w->setKeySource(std::make_shared<fwimage::FixedKey>(k.pub, "k"));
    r.w->loadImageFile(r.write(signedImage(k, 13, 1000)));
    r.read();
    r.w->flashClicked();
    QCOMPARE(r.confirmed, 1);
    QVERIFY(!r.loader.erased);
    QVERIFY(r.w->state() == FirmwareWidget::State::Ready);
  }

  void anImageBelowTheFloorCannotBeFlashed() {
    Rig r;
    Throwaway k;
    r.loader.keyFp = fwimage::keyFingerprint(k.pub);
    r.w->setKeySource(std::make_shared<fwimage::FixedKey>(k.pub, "k"));
    r.w->loadImageFile(r.write(signedImage(k, 10, 1000)));
    r.read();
    QVERIFY(!r.w->flashButton()->isEnabled());
    QVERIFY(r.w->imageCheckText().contains("below the rollback floor 12"));
    r.w->flashClicked();
    QCOMPARE(r.confirmed, 0);
  }

  void notWhileArmed() {
    Rig r;
    Throwaway k;
    r.loader.keyFp = fwimage::keyFingerprint(k.pub);
    r.w->setKeySource(std::make_shared<fwimage::FixedKey>(k.pub, "k"));
    r.w->loadImageFile(r.write(signedImage(k, 13, 1000)));
    r.read();
    QVERIFY(r.w->flashButton()->isEnabled());
    r.w->setArmed(true);
    QVERIFY(!r.w->flashButton()->isEnabled());
    r.w->flashClicked();
    QCOMPARE(r.confirmed, 0);
    r.w->setArmed(false);
    QVERIFY(r.w->flashButton()->isEnabled());
  }

  void aDroppedLinkCanBeResumed() {
    Rig r;
    Throwaway k;
    r.loader.keyFp = fwimage::keyFingerprint(k.pub);
    r.w->setKeySource(std::make_shared<fwimage::FixedKey>(k.pub, "k"));
    const QByteArray img = signedImage(k, 13, 3000);
    r.w->loadImageFile(r.write(img));
    r.read();
    r.loader.dropLinkAtWrite = 4;
    r.w->flashClicked();
    QTRY_VERIFY_WITH_TIMEOUT(r.w->state() == FirmwareWidget::State::Interrupted,
                             15000);
    QVERIFY(r.w->bannerText().contains("link dropped"));
    QVERIFY(r.w->resumeButton()->isVisibleTo(r.w.get()));
    QVERIFY(r.w->startOverButton()->isVisibleTo(r.w.get()));
    QCOMPARE(r.loader.flash.size(), 1024); // four chunks landed
    // The cable goes back in.
    r.loader.linkDown = false;
    r.loader.dropLinkAtWrite = -1;
    r.w->resumeButton()->click();
    QTRY_VERIFY_WITH_TIMEOUT(r.w->state() == FirmwareWidget::State::Done,
                             10000);
    QCOMPARE(r.loader.flash.left(img.size()), img);
    QVERIFY(r.loader.running);
  }

  // Not a check: with FIRMWARE_SHOTS=<dir> set, saves the page in each of its
  // states as PNGs, for review. Skipped otherwise.
  void saveScreenshots() {
    const QString dir = qEnvironmentVariable("FIRMWARE_SHOTS");
    if (dir.isEmpty())
      QSKIP("set FIRMWARE_SHOTS=<dir> to save screenshots");
    Theme::apply(); // the app's own dark look
    auto shot = [&](FirmwareWidget &w, const QString &name) {
      QTest::qWait(150);
      w.grab().save(dir + "/fw-" + name + ".png");
    };
    Throwaway k;
    {
      Rig r;
      r.loader.keyFp = fwimage::keyFingerprint(k.pub);
      r.w->resize(1280, 860);
      r.w->show();
      r.w->setKeySource(
          std::make_shared<fwimage::FixedKey>(k.pub, "file navix-sm.pub"));
      shot(*r.w, "empty");
      r.w->loadImageFile(
          r.write(signedImage(k, 13, 60000), "navix-sm-app-13.img"));
      r.read();
      shot(*r.w, "ready");
      r.loader.delayPerWriteMs = 40;
      r.w->flashClicked();
      QTRY_VERIFY_WITH_TIMEOUT(r.w->progressPercent() >= 40, 10000);
      shot(*r.w, "flashing");
      r.loader.delayPerWriteMs = 0;
      QTRY_VERIFY_WITH_TIMEOUT(r.w->state() == FirmwareWidget::State::Done,
                               15000);
      shot(*r.w, "done");
    }
    {
      Rig r;
      r.loader.keyFp = fwimage::keyFingerprint(k.pub);
      r.w->resize(1280, 860);
      r.w->show();
      r.w->setKeySource(
          std::make_shared<fwimage::FixedKey>(k.pub, "file navix-sm.pub"));
      r.w->loadImageFile(
          r.write(signedImage(k, 13, 60000), "navix-sm-app-13.img"));
      r.read();
      r.loader.dropLinkAtWrite = 120;
      r.w->flashClicked();
      QTRY_VERIFY_WITH_TIMEOUT(
          r.w->state() == FirmwareWidget::State::Interrupted, 15000);
      shot(*r.w, "resume");
    }
    {
      Rig r;
      r.loader.keyFp = fwimage::keyFingerprint(k.pub);
      r.loader.imageStateOverride = 0;
      r.w->resize(1280, 860);
      r.w->show();
      r.w->setKeySource(
          std::make_shared<fwimage::FixedKey>(k.pub, "file navix-sm.pub"));
      r.w->loadImageFile(
          r.write(signedImage(k, 10, 60000), "navix-sm-app-10.img"));
      r.read();
      shot(*r.w, "recover");
    }
  }

  void anOlderLoaderOffersNoResume() {
    Rig r(false);
    Throwaway k;
    r.loader.keyFp = fwimage::keyFingerprint(k.pub);
    r.w->setKeySource(std::make_shared<fwimage::FixedKey>(k.pub, "k"));
    r.w->loadImageFile(r.write(signedImage(k, 13, 3000)));
    r.read();
    r.loader.dropLinkAtWrite = 3;
    r.w->flashClicked();
    QTRY_VERIFY_WITH_TIMEOUT(r.w->state() == FirmwareWidget::State::Interrupted,
                             15000);
    QVERIFY(!r.w->resumeButton()->isVisibleTo(r.w.get()));
    QVERIFY(r.w->startOverButton()->isVisibleTo(r.w.get()));
  }
#endif
};

QTEST_MAIN(TstFirmwareWidget)
#include "tst_firmware_widget.moc"

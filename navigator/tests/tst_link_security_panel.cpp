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
// Settings > Link security panel: banner per state, key id and fingerprint,
// the confirm-before-replace/clear prompts, and the busy handling. No keys, no
// link: the panel only shows what the engine tells it.
#include "ui/widgets/LinkSecurityPanel.h"
#include "core/Theme.h"
#include "protocol/SecureLink.h"

#include <QLabel>
#include <QPushButton>
#include <QSignalSpy>
#include <QtTest>

namespace {
int st(SecureLink::State s) { return static_cast<int>(s); }
} // namespace

class TstLinkSecurityPanel : public QObject {
  Q_OBJECT

  static QPushButton *btn(LinkSecurityPanel &p, const char *name) {
    return p.findChild<QPushButton *>(name);
  }
  static QString label(LinkSecurityPanel &p, const char *name) {
    return p.findChild<QLabel *>(name)->text();
  }

private slots:
  void everyStateShowsItsOwnBannerText() {
    LinkSecurityPanel p;
    const SecureLink::State all[] = {
        SecureLink::State::Unsecured,   SecureLink::State::KeyMissing,
        SecureLink::State::KeyMismatch, SecureLink::State::WrongVehicle,
        SecureLink::State::Rollback,    SecureLink::State::KeyDamaged,
        SecureLink::State::Handshaking, SecureLink::State::Secured};
    QStringList seen;
    for (auto s : all) {
      p.setState(st(s));
      QCOMPARE(p.bannerText(), SecureLink::describe(s));
      QVERIFY(!seen.contains(p.bannerText()));
      seen << p.bannerText();
    }
  }

  void aKeyMismatchSaysCommandsAreUnavailable() {
    LinkSecurityPanel p;
    for (auto s :
         {SecureLink::State::KeyMissing, SecureLink::State::KeyMismatch,
          SecureLink::State::WrongVehicle, SecureLink::State::Rollback,
          SecureLink::State::KeyDamaged}) {
      p.setState(st(s));
      QVERIFY2(p.bannerText().contains("Commands unavailable"),
               qPrintable(p.bannerText()));
    }
    p.setState(st(SecureLink::State::Secured));
    QVERIFY(!p.bannerText().contains("unavailable"));
  }

  void keyIdAndFingerprintAreShown() {
    LinkSecurityPanel p;
    QCOMPARE(label(p, "linkSecurityKeyId"), QString("none"));
    QCOMPARE(label(p, "linkSecurityFingerprint"), QString("none"));
    p.setKeyInfo(true, "A1B2-C3D4", "amber river cedar falcon", false);
    QCOMPARE(label(p, "linkSecurityKeyId"), QString("A1B2-C3D4"));
    QCOMPARE(label(p, "linkSecurityFingerprint"),
             QString("amber river cedar falcon"));
    p.setKeyInfo(true, "A1B2-C3D4", QString(), false); // vehicle not known yet
    QVERIFY(label(p, "linkSecurityFingerprint").contains("vehicle"));
    p.setKeyInfo(false, QString(), QString(), false);
    QCOMPARE(label(p, "linkSecurityKeyId"), QString("none"));
  }

  void theDowngradeWarningShowsOnlyWhenSeen() {
    LinkSecurityPanel p;
    p.show();
    QVERIFY(!p.findChild<QLabel *>("linkSecurityDowngrade")->isVisible());
    p.setKeyInfo(false, QString(), QString(), false);
    QVERIFY(!p.findChild<QLabel *>("linkSecurityDowngrade")->isVisible());
    p.setKeyInfo(false, QString(), QString(), true);
    QVERIFY(p.findChild<QLabel *>("linkSecurityDowngrade")->isVisible());
  }

  void aDowngradeIsAKeyMismatchStateWithTheWarning() {
    LinkSecurityPanel p;
    p.show();
    p.setState(st(SecureLink::State::KeyMismatch));
    p.setKeyInfo(false, QString(), QString(), true);
    QVERIFY(p.bannerText().contains("Commands unavailable"));
    QVERIFY(p.bannerText().contains("reports no key"));
    QVERIFY(p.findChild<QLabel *>("linkSecurityDowngrade")->isVisible());
    QVERIFY(!btn(p, "linkSecurityClear")->isEnabled()); // no key on this PC
    QVERIFY(btn(p, "linkSecurityPair")->isEnabled());
  }

  void aLockedKeyringShowsItsMessageAndRetry() {
    LinkSecurityPanel p;
    p.show();
    auto *msg = p.findChild<QLabel *>("linkSecurityKeystore");
    auto *retry = p.findChild<QPushButton *>("linkSecurityRetry");
    QVERIFY(!msg->isVisible());
    QVERIFY(!retry->isVisible());
    p.setKeyStoreStatus(-1, "Getting the key...");
    QVERIFY(msg->isVisible());
    QVERIFY(!retry->isVisible());
    QSignalSpy req(&p, &LinkSecurityPanel::retryKeyRequested);
    p.setKeyStoreStatus(2, "Unlock your keyring, then retry.");
    QVERIFY(retry->isVisible());
    QVERIFY(msg->text().contains("Unlock"));
    retry->click();
    QCOMPARE(req.count(), 1);
    p.setKeyStoreStatus(0, QString()); // the key arrived
    QVERIFY(!msg->isVisible());
    QVERIFY(!retry->isVisible());
  }

  void pairWithNoKeyAsksNothingAndRequestsPairing() {
    LinkSecurityPanel p;
    int asked = 0;
    p.confirm = [&](const QString &, const QString &) {
      ++asked;
      return true;
    };
    QSignalSpy req(&p, &LinkSecurityPanel::pairRequested);
    btn(p, "linkSecurityPair")->click();
    QCOMPARE(req.count(), 1);
    QCOMPARE(asked, 0);
    QVERIFY(p.busy());
    QVERIFY(!btn(p, "linkSecurityPair")->isEnabled());
    QVERIFY(!btn(p, "linkSecurityClear")->isEnabled());
  }

  void replacingAKeyNamesTheOldKeyAndCanBeCancelled() {
    LinkSecurityPanel p;
    p.setKeyInfo(true, "A1B2-C3D4", "a b c d", false);
    QString text;
    bool answer = false;
    p.confirm = [&](const QString &, const QString &t) {
      text = t;
      return answer;
    };
    QSignalSpy req(&p, &LinkSecurityPanel::pairRequested);
    btn(p, "linkSecurityPair")->click();
    QVERIFY(text.contains("A1B2-C3D4"));
    QCOMPARE(req.count(), 0);
    QVERIFY(!p.busy());
    answer = true;
    btn(p, "linkSecurityPair")->click();
    QCOMPARE(req.count(), 1);
  }

  void clearNeedsAKeyAndAConfirmNamingIt() {
    LinkSecurityPanel p;
    QVERIFY(!btn(p, "linkSecurityClear")->isEnabled());
    p.setKeyInfo(true, "0F0F-1234", "a b c d", false);
    QVERIFY(btn(p, "linkSecurityClear")->isEnabled());
    QString text;
    bool answer = false;
    p.confirm = [&](const QString &, const QString &t) {
      text = t;
      return answer;
    };
    QSignalSpy req(&p, &LinkSecurityPanel::clearRequested);
    btn(p, "linkSecurityClear")->click();
    QVERIFY(text.contains("0F0F-1234"));
    QCOMPARE(req.count(), 0);
    answer = true;
    btn(p, "linkSecurityClear")->click();
    QCOMPARE(req.count(), 1);
    QVERIFY(p.busy());
  }

  void aResultFreesTheButtonsAndShowsItsText() {
    LinkSecurityPanel p;
    p.confirm = [](const QString &, const QString &) { return true; };
    btn(p, "linkSecurityPair")->click();
    QVERIFY(p.busy());
    p.showResult("The vehicle is armed.", false);
    QVERIFY(!p.busy());
    QCOMPARE(p.resultText(), QString("The vehicle is armed."));
    QVERIFY(btn(p, "linkSecurityPair")->isEnabled());
  }

  void aSecondPairWhileBusyIsIgnored() {
    LinkSecurityPanel p;
    QSignalSpy req(&p, &LinkSecurityPanel::pairRequested);
    p.confirm = [](const QString &, const QString &) { return true; };
    btn(p, "linkSecurityPair")->click();
    QMetaObject::invokeMethod(btn(p, "linkSecurityPair"), "click");
    QCOMPARE(req.count(), 1);
  }

  void screenshots() {
    const QString dir = qEnvironmentVariable("NAV_SHOT_DIR");
    if (dir.isEmpty())
      QSKIP("set NAV_SHOT_DIR to write PNGs of the panel states");
    struct Shot {
      const char *file;
      SecureLink::State s;
      bool key;
      bool down;
      const char *result;
    };
    const Shot shots[] = {
        {"unsecured.png", SecureLink::State::Unsecured, false, false, ""},
        {"secured.png", SecureLink::State::Secured, true, false,
         "The vehicle is paired. The link is secured."},
        {"mismatch.png", SecureLink::State::KeyMismatch, true, false, ""},
        {"missing.png", SecureLink::State::KeyMissing, false, false, ""},
        {"downgrade.png", SecureLink::State::KeyMismatch, false, true, ""},
    };
    for (const Shot &sh : shots) {
      LinkSecurityPanel p;
      p.resize(560, 330);
      // The app's dark colours, so the picture looks like the Settings pane.
      p.setStyleSheet(
          QString("LinkSecurityPanel { background:%1; } QLabel { color:%2; } "
                  "QPushButton { background:%3; color:%2; border:1px solid %4; "
                  "border-radius:4px; padding:5px 14px; } "
                  "QPushButton:disabled { color:%5; }")
              .arg(Theme::hex(Theme::kBg), Theme::hex(Theme::kText),
                   Theme::hex(Theme::kSurfaceAlt),
                   Theme::hex(Theme::kBorderStrong),
                   Theme::hex(Theme::kTextDim)));
      p.setState(st(sh.s));
      p.setKeyInfo(sh.key, "A1B2-C3D4",
                   sh.key ? "amber river cedar falcon" : "", sh.down);
      if (*sh.result)
        p.showResult(sh.result, true);
      p.show();
      QVERIFY(QTest::qWaitForWindowExposed(&p));
      QVERIFY(p.grab().save(dir + "/" + sh.file));
    }
  }
};

QTEST_MAIN(TstLinkSecurityPanel)
#include "tst_link_security_panel.moc"

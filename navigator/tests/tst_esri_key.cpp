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
// The Esri key rules: what counts as a key, how it goes into a tile URL, and
// that it can be taken out of any text again before the text is logged or
// shown.

#include "EsriKey.h"

#include <QtTest>

class TstEsriKey : public QObject {
  Q_OBJECT
private slots:
  void aKeyWithAFinalNewlineIsTrimmed() {
    QCOMPARE(esrikey::parse("AAPK1234abcd-_.=\n"),
             std::string("AAPK1234abcd-_.="));
    QCOMPARE(esrikey::parse("  AAPKx \r\n"), std::string("AAPKx"));
  }
  void textThatCannotBeAKeyGivesNoKey() {
    QVERIFY(esrikey::parse("").empty());
    QVERIFY(esrikey::parse("  \n").empty());
    QVERIFY(esrikey::parse("two words").empty());
    QVERIFY(esrikey::parse("key\nsecond line").empty());
    QVERIFY(esrikey::parse("ke&y=1").empty());
    QVERIFY(esrikey::parse("ke/y").empty());
    QVERIFY(esrikey::parse(std::string(513, 'a')).empty());
  }
  void theKeyGoesIntoEveryPlaceholder() {
    const std::string t = "https://h/{z}/{y}/{x}?token={key}&again={key}";
    QVERIFY(esrikey::needsKey(t));
    QCOMPARE(esrikey::withKey(t, "K1"),
             std::string("https://h/{z}/{y}/{x}?token=K1&again=K1"));
    QVERIFY(!esrikey::needsKey("https://h/{z}/{x}/{y}.png"));
  }
  void aKeyThatContainsThePlaceholderTextIsNotExpandedAgain() {
    // A key is plain characters, but even a hostile one must not loop.
    QCOMPARE(esrikey::withKey("a{key}b{key}", "{key}x"),
             std::string("a{key}xb{key}x"));
  }
  void redactTakesTheKeyOutOfAnyText() {
    const std::string key = "AAPKsecret123";
    const std::string url = "https://h/tile/1/2/3?token=" + key;
    const std::string msg = "Error transferring " + url +
                            " - server replied: Bad Request (" + key + ")";
    const std::string out = esrikey::redact(msg, key);
    QVERIFY2(out.find(key) == std::string::npos, out.c_str());
    QVERIFY(out.find("token=***") != std::string::npos);
  }
  void redactWithoutAKeyChangesNothing() {
    QCOMPARE(esrikey::redact("some error", ""), std::string("some error"));
  }
  void redactIsNotConfusedByTheMaskItself() {
    // A key that is part of the mask must not loop: each of the three stars
    // is replaced once, the mask is not searched again.
    QCOMPARE(esrikey::redact("a***b", "*"), std::string("a*********b"));
  }
};

QTEST_APPLESS_MAIN(TstEsriKey)
#include "tst_esri_key.moc"

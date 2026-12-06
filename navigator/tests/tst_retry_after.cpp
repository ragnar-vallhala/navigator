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
// The Retry-After header of a 429 / 503 tile answer.

#include "RetryAfter.h"

#include <QtTest>

class TstRetryAfter : public QObject {
  Q_OBJECT
private slots:
  void secondsBecomeMilliseconds() {
    QCOMPARE(retryafter::parseMs("3"), 3000LL);
    QCOMPARE(retryafter::parseMs("120"), 120000LL);
    QCOMPARE(retryafter::parseMs("  7 \r\n"), 7000LL);
  }
  void aLongHoldIsCapped() {
    QCOMPARE(retryafter::parseMs("300"), retryafter::kMaxMs);
    QCOMPARE(retryafter::parseMs("86400"), retryafter::kMaxMs);
    QCOMPARE(retryafter::parseMs("999999999"), retryafter::kMaxMs);
  }
  void anythingElseIsNoHeader() {
    QCOMPARE(retryafter::parseMs(""), 0LL);
    QCOMPARE(retryafter::parseMs("   "), 0LL);
    QCOMPARE(retryafter::parseMs("0"), 0LL);
    QCOMPARE(retryafter::parseMs("-5"), 0LL);
    QCOMPARE(retryafter::parseMs("1.5"), 0LL);
    QCOMPARE(retryafter::parseMs("soon"), 0LL);
    QCOMPARE(retryafter::parseMs("12 s"), 0LL);
    // The HTTP-date form is not read: the usual wait applies.
    QCOMPARE(retryafter::parseMs("Wed, 21 Oct 2026 07:28:00 GMT"), 0LL);
    // Too many digits to be a sane number of seconds.
    QCOMPARE(retryafter::parseMs("1234567890"), 0LL);
  }
  void onlyTooManyRequestsAndUnavailableAreHonoured() {
    QVERIFY(retryafter::honoursRetryAfter(429));
    QVERIFY(retryafter::honoursRetryAfter(503));
    for (const int s : {200, 301, 403, 404, 500, 502, 504})
      QVERIFY(!retryafter::honoursRetryAfter(s));
  }
};

QTEST_APPLESS_MAIN(TstRetryAfter)
#include "tst_retry_after.moc"

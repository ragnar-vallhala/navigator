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
// The map's wait for a whole tile server that keeps failing.

#include "ServerBackoff.h"

#include <QtTest>

using serverbackoff::Servers;

class TstServerBackoff : public QObject {
  Q_OBJECT
private slots:
  void aFewFailuresDoNotStopTheServer() {
    Servers s;
    s.failure("a.example", 1000);
    s.failure("a.example", 1000);
    QVERIFY(!s.waiting("a.example", 1000));
    QCOMPARE(s.waitUntilMs("a.example"), 0LL);
  }
  void aRunOfFailuresMakesTheWholeServerWaitWithAGrowingWait() {
    Servers s;
    long long now = 10000;
    for (int i = 0; i < serverbackoff::kFreeFailures - 1; ++i)
      s.failure("a.example", now);
    s.failure("a.example", now); // the one that starts the wait
    QCOMPARE(s.waitUntilMs("a.example"), now + 1000);
    QVERIFY(s.waiting("a.example", now + 999));
    QVERIFY(!s.waiting("a.example", now + 1000));
    s.failure("a.example", now + 1000);
    QCOMPARE(s.waitUntilMs("a.example"), now + 1000 + 2000);
    s.failure("a.example", now + 3000);
    QCOMPARE(s.waitUntilMs("a.example"), now + 3000 + 4000);
  }
  void failuresOfRequestsAlreadyOnTheirWayDoNotLengthenTheWait() {
    Servers s;
    for (int i = 0; i < 3; ++i)
      s.failure("a.example", 0); // the wait: until 1000
    for (int i = 0; i < 10; ++i)
      s.failure("a.example", 500); // in flight when it began
    QCOMPARE(s.waitUntilMs("a.example"), 1000LL);
    // The first failure after the wait is the next step.
    s.failure("a.example", 1000);
    QCOMPARE(s.waitUntilMs("a.example"), 3000LL);
  }
  void aRetryAfterHoldsTheServerAndNeverShortensAWait() {
    Servers s;
    s.hold("a.example", 5000);
    QVERIFY(s.waiting("a.example", 4999));
    QVERIFY(!s.waiting("a.example", 5000));
    // A shorter hold does not shorten the wait already set.
    s.hold("a.example", 2000);
    QCOMPARE(s.waitUntilMs("a.example"), 5000LL);
    // Failures during the hold do not lengthen it, and one success ends it.
    s.failure("a.example", 3000);
    QCOMPARE(s.waitUntilMs("a.example"), 5000LL);
    s.success("a.example");
    QVERIFY(!s.waiting("a.example", 3000));
    // A hold makes the host down until an answer (a wait that has ended still
    // counts), though it is not "troubled" and uses up no free failure.
    QVERIFY(s.down("a.example") == false); // cleared by the success above
    s.hold("a.example", 5000);
    QVERIFY(s.down("a.example"));
    QVERIFY(!s.troubled("a.example"));
    QVERIFY(!s.waiting("a.example", 5000)); // wait over: still down
    QVERIFY(s.down("a.example"));
    s.success("a.example");
    QVERIFY(!s.down("a.example"));
    // A hold does not use up the free failures.
    s.hold("b.example", 1000);
    QVERIFY(!s.waiting("b.example", 1000));
    s.failure("b.example", 1000);
    s.failure("b.example", 1000);
    QVERIFY(!s.waiting("b.example", 1000)); // two failures still free
  }
  void aHostIsTroubledAfterTheFreeFailuresUntilAnAnswer() {
    Servers s;
    QVERIFY(!s.troubled("a.example"));
    s.failure("a.example", 1000);
    s.failure("a.example", 1000);
    QVERIFY(!s.troubled("a.example")); // within the free failures
    s.failure("a.example", 1000);
    QVERIFY(s.troubled("a.example"));
    // Still troubled when the wait has ended: only an answer clears it.
    QVERIFY(!s.waiting("a.example", 1000000));
    QVERIFY(s.troubled("a.example"));
    // Another host is not affected.
    QVERIFY(!s.troubled("b.example"));
    s.success("a.example");
    QVERIFY(!s.troubled("a.example"));
    // A Retry-After hold alone is a wait, not trouble.
    s.hold("c.example", 5000);
    QVERIFY(!s.troubled("c.example"));
  }
  void theWaitStopsGrowingAtTheTileMaximum() {
    Servers s;
    long long now = 0;
    for (int i = 0; i < 60; ++i) {
      s.failure("a.example", now);
      QVERIFY(s.waitUntilMs("a.example") - now <= tileretry::kMaxMs);
      now = s.waitUntilMs("a.example"); // the next failure comes after the wait
    }
    s.failure("a.example", now);
    QCOMPARE(s.waitUntilMs("a.example") - now, tileretry::kMaxMs);
  }
  void oneSuccessEndsTheWaitAtOnce() {
    Servers s;
    for (int i = 0; i < 6; ++i)
      s.failure("a.example", 0);
    QVERIFY(s.waiting("a.example", 1));
    s.success("a.example");
    QVERIFY(!s.waiting("a.example", 1));
    // And the count starts again: two failures are free again.
    s.failure("a.example", 5);
    s.failure("a.example", 5);
    QVERIFY(!s.waiting("a.example", 5));
  }
  void serversAreIndependent() {
    Servers s;
    for (int i = 0; i < 6; ++i)
      s.failure("down.example", 0);
    QVERIFY(s.waiting("down.example", 1));
    QVERIFY(!s.waiting("fine.example", 1));
    QCOMPARE(s.waitUntilMs("fine.example"), 0LL);
  }
  void theNextWaitEndIsTheSoonestOne() {
    Servers s;
    QCOMPARE(s.nextWaitEndMs(0), 0LL);
    for (int i = 0; i < 3; ++i)
      s.failure("slow.example", 0);  // wait until 1000
    s.failure("slow.example", 1000); // the next step: until 3000
    for (int i = 0; i < 3; ++i)
      s.failure("quick.example", 100); // 1 s from 100
    QCOMPARE(s.nextWaitEndMs(0), 1100LL);
    QCOMPARE(s.nextWaitEndMs(1100), 3000LL);
    QCOMPARE(s.nextWaitEndMs(3000), 0LL);
  }
};

QTEST_APPLESS_MAIN(TstServerBackoff)
#include "tst_server_backoff.moc"

// One rule for "armed" and the state name, from the HEARTBEAT nav_state number
// through the protocol and the telemetry engine; an unknown state is shown as
// UNKNOWN and counts as armed (it used to be dropped, freezing the UI on the old
// state while the parameters already treated it as armed).
#include "DroneProtocol.h"
#include "NavState.h"
#include "TelemetryEngine.h"
#include <QByteArray>
#include <QtTest>
extern "C" {
#include "navlink_msgs.h"
}

namespace {
QByteArray heartbeat(uint8_t navState) {
  navlink_heartbeat_t m{};
  m.nav_state = navState;
  m.timestamp = 1000;
  uint8_t buf[NAVLINK_MAX_FRAME];
  const size_t n = navlink_heartbeat_encode(buf, &m, 1, 42, 1);
  return QByteArray(reinterpret_cast<const char *>(buf), int(n));
}
} // namespace

class TstNavState : public QObject {
  Q_OBJECT
private slots:
  void tableMatchesTheFirmwareEnum() {
    const char *want[] = {"UNINITIALIZED", "INIT",     "STANDBY",    "PREARM",     "ARMED",
                          "IN_AIR",        "FAILSAFE", "TERMINATED", "CALIBRATING"};
    for (int i = 0; i < 9; ++i)
      QCOMPARE(QString::fromLatin1(navstate::name(uint8_t(i))),
               QString::fromLatin1(want[i]));
  }
  void armedStates() {
    for (int i = 0; i < 256; ++i) {
      const bool expect = (i == 4 || i == 5 || i == 6 || i >= 9);
      QCOMPARE(navstate::armed(uint8_t(i)), expect);
    }
  }
  void unknownIsNamedAndArmed() {
    QCOMPARE(QString::fromLatin1(navstate::name(9)), QStringLiteral("UNKNOWN"));
    QCOMPARE(QString::fromLatin1(navstate::name(255)), QStringLiteral("UNKNOWN"));
    bool ok = false;
    QVERIFY(navstate::armedByName("UNKNOWN", &ok));
    QVERIFY(ok);
  }
  void nameAndNumberAgree() {
    for (int i = 0; i < 9; ++i) {
      bool ok = false;
      const bool byName =
          navstate::armedByName(QString::fromLatin1(navstate::name(uint8_t(i))), &ok);
      QVERIFY(ok);
      QCOMPARE(byName, navstate::armed(uint8_t(i)));
    }
  }
  void textThatIsNotAStateIsIgnored() {
    bool ok = true;
    QVERIFY(!navstate::armedByName("\x01\x02garbage", &ok));
    QVERIFY(!ok);
  }

  // ---- ArmTracker: what the vehicle did, not what the arm UI shows ----------
  // The reported bug: with no RC the FC goes STANDBY -> FAILSAFE at about 1 s,
  // armed() is true for FAILSAFE (DISARM must stay available), and the app
  // toasted "Armed" and logged an arm event for a vehicle that never armed.
  void standbyToFailsafeIsNotAnArm() {
    navstate::ArmTracker t;
    QVERIFY(!t.update(2).any());              // STANDBY
    const navstate::ArmEdges e = t.update(6); // FAILSAFE
    QVERIFY(!e.armed);
    QVERIFY(!e.disarmed);
    QVERIFY(e.failsafe);
    QVERIFY(!e.failsafeWhileArmed);
    QVERIFY(!t.confirmedArmed());
    // ... while the arm UI still shows it armed, so DISARM stays available.
    QVERIFY(navstate::armed(6));
    // Leaving FAILSAFE for STANDBY is not a disarm: it never armed.
    const navstate::ArmEdges back = t.update(2);
    QVERIFY(!back.any());
  }
  void armedToFailsafeKeepsTheArmedState() {
    navstate::ArmTracker t;
    t.update(2);
    QVERIFY(t.update(4).armed); // ARMED
    QVERIFY(t.confirmedArmed());
    const navstate::ArmEdges e = t.update(6); // FAILSAFE in flight
    QVERIFY(!e.armed);
    QVERIFY(!e.disarmed);
    QVERIFY(e.failsafe);
    QVERIFY(e.failsafeWhileArmed);
    QVERIFY(t.confirmedArmed());
    // Landing and disarming after the failsafe is a disarm, once.
    const navstate::ArmEdges d = t.update(2);
    QVERIFY(d.disarmed);
    QVERIFY(!d.armed);
    QVERIFY(!t.confirmedArmed());
    QVERIFY(!t.update(2).any());
  }
  void failsafeThenArmedIsAnArm() {
    navstate::ArmTracker t;
    t.update(2);
    t.update(6);                              // FAILSAFE, never armed
    const navstate::ArmEdges e = t.update(4); // then really armed
    QVERIFY(e.armed);
    QVERIFY(!e.failsafe);
    QVERIFY(t.confirmedArmed());
  }
  void armedStatesAreNotRearmedByEachOther() {
    navstate::ArmTracker t;
    QVERIFY(t.update(4).armed);
    QVERIFY(!t.update(5).any()); // ARMED -> IN_AIR
    QVERIFY(!t.update(4).any()); // IN_AIR -> ARMED
    QVERIFY(t.update(2).disarmed);
  }
  void unknownStateKeepsWhatWasKnown() {
    navstate::ArmTracker t;
    t.update(2);
    QVERIFY(!t.update(77).any()); // a state this build does not know
    QVERIFY(!t.confirmedArmed());
    t.update(4);
    QVERIFY(!t.update(77).any());
    QVERIFY(t.confirmedArmed());
    QVERIFY(t.update(2).disarmed);
  }
  // Every state to every state, from a tracker that has seen `from`: whatever
  // the pair, an arm edge needs ARMED or IN_AIR as the new state, a disarm edge
  // needs a known state that is not armed, and the failsafe edge is exactly
  // "entered FAILSAFE".
  void everyTransitionFollowsTheRule() {
    QList<int> states;
    for (int i = 0; i < 9; ++i)
      states << i;
    states << 9 << 77 << 255; // not known to this build
    for (int from : states) {
      for (int to : states) {
        navstate::ArmTracker t;
        const navstate::ArmEdges first = t.update(uint8_t(from));
        const navstate::ArmEdges e = t.update(uint8_t(to));
        const QString what = QStringLiteral("%1 -> %2").arg(from).arg(to);
        const bool toArmed = to == 4 || to == 5;
        const bool toKnownIdle = to < 9 && !toArmed && to != 6;
        QVERIFY2(!e.armed || toArmed, qPrintable(what));
        QVERIFY2(!e.disarmed || toKnownIdle, qPrintable(what));
        QVERIFY2(!(e.armed && e.disarmed), qPrintable(what));
        QVERIFY2(e.failsafe == (to == 6 && from != 6), qPrintable(what));
        QVERIFY2(!e.failsafeWhileArmed || e.failsafe, qPrintable(what));
        // A fresh tracker's first state: armed on ARMED / IN_AIR only.
        QCOMPARE(first.armed, from == 4 || from == 5);
        QVERIFY(!first.disarmed);
        // Arming needs the previous state to have been unarmed.
        if (e.armed)
          QVERIFY2(!(from == 4 || from == 5), qPrintable(what));
        // Disarming needs the previous state to have been armed.
        if (e.disarmed)
          QVERIFY2(from == 4 || from == 5, qPrintable(what));
      }
    }
  }
  void trackerByNameIgnoresTextThatIsNotAState() {
    navstate::ArmTracker t;
    QCOMPARE(navstate::indexByName("STANDBY"), 2);
    QCOMPARE(navstate::indexByName("FAILSAFE"), 6);
    QCOMPARE(navstate::indexByName("UNKNOWN"), navstate::kUnknownIndex);
    QCOMPARE(navstate::indexByName("\x01\x02garbage"), -1);
    t.updateByName("ARMED");
    QVERIFY(t.confirmedArmed());
    QVERIFY(!t.updateByName("\x01\x02garbage").any());
    QVERIFY(t.confirmedArmed());
    QVERIFY(t.updateByName("STANDBY").disarmed);
  }
  // Through the real protocol and engine, the way MainWindow reads it: STANDBY
  // -> FAILSAFE shows armed to the UI and is no arm event.
  void heartbeatStandbyToFailsafeThroughTheEngine() {
    TelemetryEngine eng;
    DroneProtocol *p = eng.protocol();
    navstate::ArmTracker t;
    p->processData(heartbeat(2)); // STANDBY
    t.updateByName(eng.snapshot().vehicleState);
    p->processData(heartbeat(6)); // FAILSAFE
    QCOMPARE(eng.snapshot().vehicleState, QStringLiteral("FAILSAFE"));
    QVERIFY(eng.snapshot().armed); // the UI rule: DISARM stays available
    const navstate::ArmEdges e = t.updateByName(eng.snapshot().vehicleState);
    QVERIFY(e.failsafe);
    QVERIFY(!e.armed);
    QVERIFY(!t.confirmedArmed());
    p->processData(heartbeat(4)); // ARMED, then FAILSAFE in flight
    QVERIFY(t.updateByName(eng.snapshot().vehicleState).armed);
    p->processData(heartbeat(6));
    const navstate::ArmEdges f = t.updateByName(eng.snapshot().vehicleState);
    QVERIFY(f.failsafe && f.failsafeWhileArmed);
    QVERIFY(eng.snapshot().armed);
  }

  // Through the real protocol and engine: a heartbeat with a state number the
  // build does not know must reach the snapshot as UNKNOWN + armed, and a
  // known disarmed state afterwards must clear it.
  void heartbeatDrivesTheSnapshot() {
    TelemetryEngine eng;
    DroneProtocol *p = eng.protocol();
    p->processData(heartbeat(2)); // STANDBY
    QCOMPARE(eng.snapshot().vehicleState, QStringLiteral("STANDBY"));
    QVERIFY(!eng.snapshot().armed);
    p->processData(heartbeat(5)); // IN_AIR
    QCOMPARE(eng.snapshot().vehicleState, QStringLiteral("IN_AIR"));
    QVERIFY(eng.snapshot().armed);
    p->processData(heartbeat(77)); // not a state this build knows
    QCOMPARE(eng.snapshot().vehicleState, QStringLiteral("UNKNOWN"));
    QVERIFY(eng.snapshot().armed);
    p->processData(heartbeat(2));
    QCOMPARE(eng.snapshot().vehicleState, QStringLiteral("STANDBY"));
    QVERIFY(!eng.snapshot().armed);
  }
};

QTEST_MAIN(TstNavState)
#include "tst_nav_state.moc"

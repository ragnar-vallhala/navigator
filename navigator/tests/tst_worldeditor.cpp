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
// tst_worldeditor.cpp — World tab preset wiring, driven through the real
// widget handlers (offscreen). Guards the bug where applying a preset left the
// widgets stale, so a later edit wrote the previous biome back over the preset.
// Also: procedural worlds are endless, so there is no finite meadow/size to
// pick; terrain edits apply live (after a short pause, flushed here), a preset
// pick asks before replacing hand-placed obstacles, and one step can be undone.
#include <QtTest/QtTest>

#include "ui/widgets/WorldEditorWidget.h"
#include "vsim/ProceduralWorld.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QLabel>
#include <QPushButton>
#include <QSignalSpy>
#include <QSpinBox>
#include <QTemporaryDir>

class TstWorldEditor : public QObject {
  Q_OBJECT
private:
  using Choice = WorldEditorWidget::ObstacleChoice;
  static void answer(WorldEditorWidget &we, Choice c, int *asked = nullptr) {
    we.setObstacleAsker([c, asked](int) {
      if (asked)
        ++*asked;
      return c;
    });
  }
  static void pick(WorldEditorWidget &we, const char *id) {
    answer(we, Choice::Replace); // never block on the dialog
    const int i = we.procPreset_->findData(QString::fromLatin1(id));
    QVERIFY(i > 0);
    we.procPreset_->setCurrentIndex(i); // the user's combo path
  }
  static void flush(WorldEditorWidget &we) { we.flushPendingApply(); }

  QTemporaryDir dataDir_; // private user-preset store (XDG_DATA_HOME)

  static QPushButton *button(WorldEditorWidget &we, const QString &text) {
    for (QPushButton *b : we.findChildren<QPushButton *>())
      if (b->text() == text)
        return b;
    return nullptr;
  }

private slots:
  void initTestCase() {
    QVERIFY(dataDir_.isValid());
    qputenv("XDG_DATA_HOME", dataDir_.path().toLocal8Bit());
  }

  void userPresetSaveListSelectDelete() {
    WorldEditorWidget we;
    const int builtins = we.procPreset_->count();
    QPushButton *del = button(we, "Delete preset");
    QVERIFY(button(we, "Save as preset\u2026"));
    QVERIFY(del);
    QVERIFY(!del->isEnabled());

    vsim::WorldConfig w;
    QVERIFY(vsim::applyWorldPreset(w, "forest", 5));
    we.setConfig(w);
    const auto nObs = we.config().obstacles.size();
    QVERIFY(nObs > 0);
    QCOMPARE(we.saveUserPreset(" My Forest ", false),
             vsim::UserPresetStore::SaveResult::Ok);
    QCOMPARE(we.procPreset_->count(), builtins + 2); // separator + entry
    QCOMPARE(we.userPresetName(), QString("My Forest"));
    QVERIFY(del->isEnabled());

    // Another world, then pick the user preset: the saved world comes back.
    pick(we, "desert");
    QVERIFY(!del->isEnabled());
    QCOMPARE(we.config().proceduralBiome, QString("desert"));
    QSignalSpy applied(&we, &WorldEditorWidget::worldApplied);
    QSignalSpy obs(&we, &WorldEditorWidget::obstaclesChanged);
    const int i = we.procPreset_->findData(QStringLiteral("user:My Forest"));
    QVERIFY(i > 0);
    we.procPreset_->setCurrentIndex(i);
    QCOMPARE(we.config().proceduralBiome, QString("forest"));
    QCOMPARE(we.config().obstacles.size(), nObs);
    QCOMPARE(we.userPresetName(), QString("My Forest")); // combo stays on it
    QVERIFY(del->isEnabled());
    QVERIFY(!applied.isEmpty() && !obs.isEmpty()); // pushed like Load...

    QVERIFY(we.deleteUserPreset("My Forest"));
    QCOMPARE(we.procPreset_->count(), builtins);
    QCOMPARE(we.procPreset_->currentData().toString(), QString());
    QVERIFY(!del->isEnabled());
    WorldEditorWidget we2; // a later launch sees it gone
    QCOMPARE(we2.procPreset_->count(), builtins);
  }

  void userPresetRejectsBadAndBuiltInNames() {
    WorldEditorWidget we;
    using R = vsim::UserPresetStore::SaveResult;
    QCOMPARE(we.saveUserPreset("../x", false), R::InvalidName);
    QCOMPARE(we.saveUserPreset("", false), R::InvalidName);
    QCOMPARE(we.saveUserPreset("forest", false), R::Reserved);
    QCOMPARE(we.saveUserPreset("Custom", false), R::Reserved);
    QCOMPARE(we.saveUserPreset("W1", false), R::Ok);
    QCOMPARE(we.saveUserPreset("w1", false), R::Exists);
    QVERIFY(we.deleteUserPreset("W1"));
  }

  void presetSyncsWidgets() {
    WorldEditorWidget we;
    pick(we, "desert");
    const auto &c = we.config();
    QCOMPARE(c.proceduralBiome, QString("desert"));
    QCOMPARE(c.worldPreset, QString("desert"));
    // Every widget shows the preset, not the previous world.
    QCOMPARE(we.procBiome_->currentData().toString(), QString("endless"));
    QCOMPARE(float(we.procKnobSpins_[0]->value()), c.field.heightM);
    QCOMPARE(we.procPreset_->currentData().toString(), QString("desert"));
    pick(we, "alpine");
    QCOMPARE(we.config().proceduralBiome, QString("alpine"));
    QCOMPARE(we.procPreset_->currentData().toString(), QString("alpine"));
    QCOMPARE(float(we.procKnobSpins_[0]->value()), we.config().field.heightM);
  }

  // Editing a knob keeps the preset (marked modified, with Reset) instead of
  // silently turning into Custom, and survives the live apply.
  void knobEditKeepsPresetAndMarksItModified() {
    WorldEditorWidget we;
    pick(we, "desert");
    const auto preset = we.config(); // copy of the applied preset
    QVERIFY(!we.resetBtn_->isEnabled());
    we.procKnobSpins_[0]->setValue(20.0); // user edits Peak height
    QCOMPARE(we.config().worldPreset, QString("desert")); // still the preset
    QVERIFY(we.procPreset_->currentText().contains("(modified)"));
    QVERIFY(we.resetBtn_->isEnabled());
    flush(we);
    const auto &c = we.config();
    QCOMPARE(c.proceduralBiome, QString("desert"));
    QCOMPARE(c.proceduralSizeM, preset.proceduralSizeM);
    QCOMPARE(c.field.shape, preset.field.shape);
    QCOMPARE(c.field.palette, preset.field.palette);
    QCOMPARE(c.field.featureM, preset.field.featureM);
    QCOMPARE(c.field.heightM, 20.0f); // the edit survived the apply
    QCOMPARE(c.obstacles.size(), preset.obstacles.size());
    QVERIFY(we.procPreset_->currentText().contains("(modified)"));
  }

  void resetPutsTheKnobsBackAndKeepsObstacles() {
    WorldEditorWidget we;
    pick(we, "forest");
    const auto preset = we.config();
    we.procKnobSpins_[0]->setValue(preset.field.heightM + 15.0);
    we.onAddObstacle(vsim::Obstacle::Box);
    QCOMPARE(we.config().obstacles.size(), preset.obstacles.size() + 1);
    QVERIFY(we.resetBtn_->isEnabled());
    we.resetBtn_->click();
    QCOMPARE(we.config().field.heightM, preset.field.heightM);
    QCOMPARE(float(we.procKnobSpins_[0]->value()), preset.field.heightM);
    QCOMPARE(we.config().obstacles.size(), preset.obstacles.size() + 1); // kept
    QVERIFY(!we.procPreset_->currentText().contains("(modified)"));
    QVERIFY(!we.resetBtn_->isEnabled());
  }

  // The live apply: a knob or seed edit reaches the world on its own after the
  // pause, without any button.
  void editsApplyLiveAfterThePause() {
    WorldEditorWidget we;
    pick(we, "hills");
    QSignalSpy mesh(&we, &WorldEditorWidget::worldMeshChanged);
    we.procKnobSpins_[0]->setValue(33.0);
    QCOMPARE(mesh.count(), 0); // not on every step
    QTRY_VERIFY_WITH_TIMEOUT(mesh.count() == 1, 2000);
    QCOMPARE(we.config().field.heightM, 33.0f);
    we.procKnobSpins_[0]->setValue(34.0);
    we.procKnobSpins_[0]->setValue(35.0); // a burst is one apply
    QTRY_VERIFY_WITH_TIMEOUT(mesh.count() == 2, 2000);
    QTest::qWait(500);
    QCOMPARE(mesh.count(), 2);
  }

  void seedEditRerollsSamePreset() {
    WorldEditorWidget we;
    pick(we, "alpine");
    const auto preset = we.config();
    we.procSeed_->setValue(77); // user edits the seed field
    // Merely editing the seed must not clobber the biome.
    QCOMPARE(we.config().proceduralBiome, QString("alpine"));
    QCOMPARE(we.config().proceduralSizeM, preset.proceduralSizeM);
    flush(we);
    const auto &c = we.config();
    QCOMPARE(c.proceduralSeed, quint32(77));
    QCOMPARE(c.worldPreset, QString("alpine"));
    QCOMPARE(c.proceduralBiome, QString("alpine"));
    QCOMPARE(c.proceduralSizeM, preset.proceduralSizeM);
    QCOMPARE(c.field.heightM, preset.field.heightM);
    QCOMPARE(c.field.seed, quint32(77));
  }

  void newSeedButtonPicksAnotherSeedAndRebuilds() {
    WorldEditorWidget we;
    pick(we, "hills");
    const quint32 before = we.config().proceduralSeed;
    we.diceBtn_->click();
    flush(we);
    QVERIFY(we.config().proceduralSeed != before);
    QCOMPARE(we.config().field.seed, we.config().proceduralSeed);
    QCOMPARE(we.config().worldPreset, QString("hills"));
  }

  // Picking a preset over obstacles the user placed asks first.
  void presetPickAsksBeforeReplacingHandPlacedObstacles() {
    WorldEditorWidget we;
    vsim::WorldConfig w; // a custom world with two placed obstacles
    vsim::Obstacle o;
    w.obstacles.push_back(o);
    w.obstacles.push_back(o);
    we.setConfig(w);
    const int i = we.procPreset_->findData(QStringLiteral("hills"));
    QVERIFY(i > 0);

    int asked = 0;
    answer(we, Choice::Cancel, &asked);
    we.procPreset_->setCurrentIndex(i);
    QCOMPARE(asked, 1);
    QCOMPARE(we.config().worldPreset, QString()); // nothing changed
    QCOMPARE(we.config().obstacles.size(), 2);
    QCOMPARE(we.procPreset_->currentIndex(), 0);  // the combo went back

    answer(we, Choice::Keep, &asked);
    we.procPreset_->setCurrentIndex(i);
    QCOMPARE(asked, 2);
    QCOMPARE(we.config().worldPreset, QString("hills"));
    QCOMPARE(we.config().obstacles.size(), 2); // terrain from the preset, mine kept

    // Mine again, and replace this time.
    we.setConfig(w);
    answer(we, Choice::Replace, &asked);
    we.procPreset_->setCurrentIndex(i);
    QCOMPARE(asked, 3);
    QCOMPARE(we.config().worldPreset, QString("hills"));
    QVERIFY(we.config().obstacles.size() != 2 ||
            we.config().obstacles.isEmpty()); // hills places none of its own
  }

  // A preset's own obstacles are not "theirs": no question until they edit.
  void noQuestionForThePresetsOwnObstaclesUntilTheyAreEdited() {
    WorldEditorWidget we;
    int asked = 0;
    answer(we, Choice::Replace, &asked);
    const int forest = we.procPreset_->findData(QStringLiteral("forest"));
    const int hills = we.procPreset_->findData(QStringLiteral("hills"));
    we.procPreset_->setCurrentIndex(forest);
    we.procPreset_->setCurrentIndex(hills);
    we.procPreset_->setCurrentIndex(forest);
    QCOMPARE(asked, 0);
    we.onAddObstacle(vsim::Obstacle::Box); // now they have edited the list
    we.procPreset_->setCurrentIndex(hills);
    QCOMPARE(asked, 1);
  }

  void undoGoesBackOneStepAfterAPresetPick() {
    WorldEditorWidget we;
    pick(we, "alpine");
    QVERIFY(we.undoBtn_->isEnabled());
    const auto alpine = we.config();
    pick(we, "desert");
    QCOMPARE(we.config().worldPreset, QString("desert"));
    we.undoBtn_->click();
    QCOMPARE(we.config().worldPreset, QString("alpine"));
    QCOMPARE(we.config().field.heightM, alpine.field.heightM);
    QCOMPARE(we.procPreset_->currentData().toString(), QString("alpine"));
    QVERIFY(!we.undoBtn_->isEnabled()); // one step only
  }

  // Undo goes back to the last APPLIED world, terrain and obstacles together,
  // also when the seed was changed and the pause had not run yet.
  void undoAfterNewSeedRestoresTheOldWorld() {
    WorldEditorWidget we;
    pick(we, "forest");
    const auto before = we.config();
    QVERIFY(!before.obstacles.isEmpty());
    we.diceBtn_->click();
    flush(we);
    QVERIFY(we.config().proceduralSeed != before.proceduralSeed);
    we.undoBtn_->click();
    QCOMPARE(we.config().proceduralSeed, before.proceduralSeed);
    QCOMPARE(we.config().field.seed, before.field.seed);
    QCOMPARE(we.config().obstacles.size(), before.obstacles.size());
    QCOMPARE(we.config().obstacles[0].pos, before.obstacles[0].pos);
    // The same without waiting for the pause: Undo is of the applied state.
    we.diceBtn_->click();
    we.undoBtn_->click();
    QCOMPARE(we.config().proceduralSeed, before.proceduralSeed);
  }

  void everyEditIsAnUndoStep() {
    WorldEditorWidget we;
    pick(we, "hills");
    // A knob edit.
    const float h = we.config().field.heightM;
    we.procKnobSpins_[0]->setValue(h + 10.0);
    flush(we);
    QVERIFY(we.undoBtn_->isEnabled());
    we.undoBtn_->click();
    QCOMPARE(we.config().field.heightM, h);
    // A seed change on a Custom world.
    vsim::WorldConfig w;
    QVERIFY(vsim::applyWorldPreset(w, "hills", 5));
    w.worldPreset.clear();
    we.setConfig(w);
    QVERIFY(!we.undoBtn_->isEnabled());
    we.procSeed_->setValue(99);
    flush(we);
    QVERIFY(we.undoBtn_->isEnabled());
    we.undoBtn_->click();
    QCOMPARE(we.config().proceduralSeed, quint32(5));
    // An obstacle edit.
    const auto n = we.config().obstacles.size();
    we.onAddObstacle(vsim::Obstacle::Box);
    QVERIFY(we.undoBtn_->isEnabled());
    we.undoBtn_->click();
    QCOMPARE(we.config().obstacles.size(), n);
  }

  // A preset's own obstacles stay the preset's after a Load or a restart: New
  // seed re-rolls them, and picking another world does not ask.
  void presetObstaclesAreNotHandPlacedAfterSetConfig() {
    vsim::WorldConfig w;
    QVERIFY(vsim::applyWorldPreset(w, "forest", 5));
    w.worldPreset = QStringLiteral("forest");
    QVERIFY(!w.obstacles.isEmpty());
    WorldEditorWidget we;
    int asked = 0;
    answer(we, Choice::Cancel, &asked);
    we.setConfig(w);
    QVERIFY(!we.resetBtn_->isEnabled());
    we.diceBtn_->click();
    flush(we);
    vsim::WorldConfig again;
    QVERIFY(vsim::applyWorldPreset(again, "forest", we.config().proceduralSeed));
    QCOMPARE(we.config().obstacles.size(), again.obstacles.size());
    QCOMPARE(we.config().obstacles[0].pos, again.obstacles[0].pos);
    we.setConfig(w);
    we.procPreset_->setCurrentIndex(we.procPreset_->findData(QStringLiteral("hills")));
    QCOMPARE(asked, 0); // not asked: the gates are the preset's own
    QCOMPARE(we.config().worldPreset, QString("hills"));
    // One obstacle changed by hand, and then it is asked and kept on a re-roll.
    we.setConfig(w);
    w.obstacles[0].pos += QVector3D(1, 1, 0);
    we.setConfig(w);
    we.procPreset_->setCurrentIndex(we.procPreset_->findData(QStringLiteral("alpine")));
    QCOMPARE(asked, 1);
  }

  void modifiedMarkSurvivesSetConfig() {
    WorldEditorWidget we;
    pick(we, "hills");
    we.procKnobSpins_[0]->setValue(we.config().field.heightM + 20.0);
    flush(we);
    const auto tuned = we.config();
    WorldEditorWidget later; // a restart: the saved world is set back
    later.setConfig(tuned);
    QVERIFY(later.resetBtn_->isEnabled());
    QVERIFY(later.procPreset_->currentText().contains("(modified)"));
    vsim::WorldConfig plain;
    QVERIFY(vsim::applyWorldPreset(plain, "hills", 7));
    plain.worldPreset = QStringLiteral("hills");
    later.setConfig(plain);
    QVERIFY(!later.resetBtn_->isEnabled());
    QVERIFY(!later.procPreset_->currentText().contains("(modified)"));
  }

  // Picking a saved world asks the same question as picking a built-in one.
  void userPresetPickAsksBeforeReplacingHandPlacedObstacles() {
    WorldEditorWidget we;
    vsim::WorldConfig f;
    QVERIFY(vsim::applyWorldPreset(f, "forest", 5));
    we.setConfig(f);
    QCOMPARE(we.saveUserPreset("Ask Forest", false),
             vsim::UserPresetStore::SaveResult::Ok);
    vsim::WorldConfig w; // a custom world with three placed obstacles
    w.obstacles.push_back(vsim::Obstacle());
    w.obstacles.push_back(vsim::Obstacle());
    w.obstacles.push_back(vsim::Obstacle());
    we.setConfig(w);
    const int i = we.procPreset_->findData(QStringLiteral("user:Ask Forest"));
    QVERIFY(i > 0);
    int asked = 0;
    answer(we, Choice::Cancel, &asked);
    we.procPreset_->setCurrentIndex(i);
    QCOMPARE(asked, 1);
    QCOMPARE(we.config().obstacles.size(), 3); // nothing changed
    QCOMPARE(we.procPreset_->currentIndex(), 0);
    answer(we, Choice::Keep, &asked);
    we.procPreset_->setCurrentIndex(i);
    QCOMPARE(asked, 2);
    QCOMPARE(we.config().proceduralBiome, f.proceduralBiome); // its terrain
    QCOMPARE(we.config().obstacles.size(), 3);                // my obstacles
    // Replace brings the saved world's own obstacles; Undo is one step back.
    we.setConfig(w);
    answer(we, Choice::Replace, &asked);
    we.procPreset_->setCurrentIndex(i);
    QCOMPARE(asked, 3);
    QCOMPARE(we.config().obstacles.size(), f.obstacles.size());
    we.undoBtn_->click();
    QCOMPARE(we.config().obstacles.size(), 3);
    QCOMPARE(we.config().proceduralBiome, w.proceduralBiome);
    QVERIFY(we.deleteUserPreset("Ask Forest"));
  }

  // Cancelling the question must not lose a seed or knob edit that was still
  // waiting for its pause.
  void cancelKeepsAPendingEdit() {
    WorldEditorWidget we;
    vsim::WorldConfig w;
    QVERIFY(vsim::applyWorldPreset(w, "hills", 5));
    w.worldPreset.clear();
    w.obstacles.push_back(vsim::Obstacle()); // theirs: picking will ask
    we.setConfig(w);
    QSignalSpy mesh(&we, &WorldEditorWidget::worldMeshChanged);
    we.procKnobSpins_[0]->setValue(33.0); // not applied yet
    int asked = 0;
    answer(we, Choice::Cancel, &asked);
    we.procPreset_->setCurrentIndex(we.procPreset_->findData(QStringLiteral("desert")));
    QCOMPARE(asked, 1);
    QCOMPARE(we.config().field.heightM, 33.0f); // the edit is still there
    QVERIFY(mesh.count() >= 1);                 // and was applied
    QCOMPARE(float(we.procKnobSpins_[0]->value()), 33.0f);
  }

  // Undo is for the terrain and the obstacles only: a Physics Apply or a world
  // mesh change in between is not rolled back, and not written back as old.
  void undoLeavesPhysicsAndMeshAlone() {
    WorldEditorWidget we;
    pick(we, "hills");
    we.gravity_->setValue(5.0);
    we.onApply(); // the Physics Apply
    QCOMPARE(we.config().gravity, 5.0f);
    we.cfg_.worldMeshPath = QStringLiteral("city.glb"); // a mesh import
    const quint32 seed = we.config().proceduralSeed;
    we.diceBtn_->click();
    flush(we);
    we.undoBtn_->click();
    QCOMPARE(we.config().proceduralSeed, seed); // the terrain went back
    QCOMPARE(we.config().gravity, 5.0f);        // physics did not
    QCOMPARE(we.gravity_->value(), 5.0);
    QCOMPARE(we.config().worldMeshPath, QString("city.glb"));
  }

  // Mountains does nothing on a dune world, so it is hidden there only.
  void mountainsIsHiddenOnlyOnADuneWorld() {
    WorldEditorWidget we;
    pick(we, "desert");
    QCOMPARE(we.config().field.shape, 1);
    QVERIFY(we.mountainsSpin_->isHidden());
    pick(we, "alpine");
    QVERIFY(!we.mountainsSpin_->isHidden());
    pick(we, "flat");
    QVERIFY(!we.mountainsSpin_->isHidden());
    // A restored world gets the same: nothing to remember from the last one.
    vsim::WorldConfig w;
    QVERIFY(vsim::applyWorldPreset(w, "desert", 3));
    we.setConfig(w);
    QVERIFY(we.mountainsSpin_->isHidden());
  }

  // "(modified)" is the same test live and after a reload: only the four terrain
  // knobs count, and turning one back to the preset's value clears it.
  void modifiedMeansTheSameLiveAndAfterAReload() {
    WorldEditorWidget we;
    pick(we, "hills");
    const double h = we.procKnobSpins_[0]->value();
    we.procKnobSpins_[0]->setValue(h + 10.0);
    QVERIFY(we.procPreset_->currentText().contains("(modified)"));
    we.procKnobSpins_[0]->setValue(h); // back to the preset's value
    QVERIFY(!we.procPreset_->currentText().contains("(modified)"));
    QVERIFY(!we.resetBtn_->isEnabled());
    // A Looks knob (not one of the four terrain knobs) is not a modification.
    if (we.procKnobSpins_.size() > 4) {
      QDoubleSpinBox *look = we.procKnobSpins_[4];
      look->setValue(look->value() == look->maximum() ? look->minimum()
                                                      : look->maximum());
      QVERIFY(!we.procPreset_->currentText().contains("(modified)"));
      WorldEditorWidget later;
      later.setConfig(we.config());
      QVERIFY(!later.procPreset_->currentText().contains("(modified)"));
    }
  }

  // The world source is an explicit choice: a generated world, or a mesh file.
  void worldSourceIsAnExplicitChoice() {
    WorldEditorWidget we;
    pick(we, "desert");
    QCOMPARE(we.procBiome_->currentData().toString(), QString("endless"));
    QSignalSpy mesh(&we, &WorldEditorWidget::worldMeshChanged);
    we.procBiome_->setCurrentIndex(we.procBiome_->findData(QString()));
    QCOMPARE(we.config().proceduralBiome, QString()); // a mesh world
    QCOMPARE(mesh.count(), 1);
    // Back to generated: a world, not the leftover preset biome.
    we.procBiome_->setCurrentIndex(we.procBiome_->findData(QStringLiteral("endless")));
    QVERIFY(vsim::isStreamedBiome(we.config().proceduralBiome));
    QCOMPARE(mesh.count(), 2);
  }

  // The relief height survives a save and a restart (.vworld and the restart path
  // both go through the procedural JSON); an old file without it loads as none.
  void reliefSurvivesSerialization() {
    vsim::WorldConfig w;
    QVERIFY(vsim::applyWorldPreset(w, "alpine", 5));
    QVERIFY(w.field.reliefM > 0.0f);
    const QString json = WorldEditorWidget::serializeProcedural(w);
    vsim::WorldConfig back;
    QVERIFY(WorldEditorWidget::deserializeProcedural(back, json));
    QCOMPARE(back.field.reliefM, w.field.reliefM);
    vsim::WorldConfig old;
    old.field.reliefM = 0.25f; // stale value must not leak into an old file
    QVERIFY(WorldEditorWidget::deserializeProcedural(
        old, QStringLiteral("{\"biome\":\"alpine\",\"seed\":5}")));
    QCOMPARE(old.field.reliefM, 0.0f);
  }

  // The crest softening survives a save and a restart; an old file without it
  // loads sharp, so a world saved before the knob existed keeps its terrain.
  void ridgeSoftSurvivesSerialization() {
    vsim::WorldConfig w;
    QVERIFY(vsim::applyWorldPreset(w, "alpine", 5));
    QVERIFY(w.field.ridgeSoft > 0.0f);
    const QString json = WorldEditorWidget::serializeProcedural(w);
    vsim::WorldConfig back;
    QVERIFY(WorldEditorWidget::deserializeProcedural(back, json));
    QCOMPARE(back.field.ridgeSoft, w.field.ridgeSoft);
    vsim::WorldConfig old;
    old.field.ridgeSoft = 0.2f; // stale value must not leak into an old file
    QVERIFY(WorldEditorWidget::deserializeProcedural(
        old, QStringLiteral("{\"biome\":\"alpine\",\"seed\":5}")));
    QCOMPARE(old.field.ridgeSoft, 0.0f);
    // Every other preset keeps the sharp ridges.
    vsim::WorldConfig h;
    QVERIFY(vsim::applyWorldPreset(h, "hills", 5));
    QCOMPARE(h.field.ridgeSoft, 0.0f);
  }

  void legacyFiniteMeadowLoadsAsEndless() {
    WorldEditorWidget we;
    // No finite arena entry and no size/resolution controls any more.
    for (int i = 0; i < we.procBiome_->count(); ++i)
      QVERIFY(we.procBiome_->itemData(i).toString() != QLatin1String("meadow"));
    // An old save of the finite meadow (with its size/resolution) streams now.
    vsim::WorldConfig w;
    QVERIFY(WorldEditorWidget::deserializeProcedural(
        w, QStringLiteral("{\"biome\":\"meadow\",\"seed\":21,"
                          "\"size_m\":300,\"resolution\":192}")));
    QCOMPARE(w.proceduralBiome, QString("endless"));
    QCOMPARE(w.field.palette, int(vsim::procgen::kPalMeadow)); // keeps its look
    QCOMPARE(w.proceduralSeed, quint32(21));
    QVERIFY(vsim::isStreamedBiome(w.proceduralBiome));
    we.setConfig(w);
    QCOMPARE(we.procBiome_->currentData().toString(), QString("endless"));
  }

  void meadowPresetKeepsMeadowLook() {
    vsim::WorldConfig w;
    QVERIFY(vsim::applyWorldPreset(w, "meadow", 9));
    QVERIFY(vsim::isStreamedBiome(w.proceduralBiome));
    QCOMPARE(w.field.palette, int(vsim::procgen::kPalMeadow));
    QCOMPARE(w.field.seed, quint32(9));
    QCOMPARE(w.flora.seed, quint32(9));
    // Not the Endless look: a different palette from the bare endless default.
    QVERIFY(w.field.palette != vsim::procgen::FieldParams{}.palette);
  }

  void everyPresetStreams() {
    for (const auto &p : vsim::worldPresetList()) {
      vsim::WorldConfig w;
      QVERIFY(vsim::applyWorldPreset(w, p.first, 5));
      QVERIFY2(vsim::isStreamedBiome(w.proceduralBiome), qPrintable(p.first));
    }
    QVERIFY(!vsim::isStreamedBiome(QString()));
  }

  // The barometer section: its spinboxes stop at the engine's limits (the same
  // numbers tst_sitl_engine proves SimWorker accepts at the top and refuses just
  // beyond), Apply is staged, and applying emits baroApplied with the values.
  void baroSectionStagesAndAppliesWithinTheEnginesLimits() {
    WorldEditorWidget we;
    QCOMPARE(we.baroNoise_->maximum(), 500.0);
    QCOMPARE(we.baroWalk_->maximum(), 50.0);
    QCOMPARE(we.baroLag_->maximum(), 2000.0);
    QCOMPARE(we.baroRate_->maximum(), 1000.0);
    QCOMPARE(we.baroNoise_->minimum(), 0.0);
    QCOMPARE(we.baroRate_->minimum(), 0.0);
    QVERIFY(!we.baroApplyBtn_->isEnabled()); // clean at start
    QSignalSpy spy(&we, &WorldEditorWidget::baroApplied);
    we.baroNoise_->setValue(3.0);
    we.baroWalk_->setValue(0.25);
    we.baroLag_->setValue(120.0);
    we.baroRate_->setValue(25.0);
    QVERIFY(we.baroApplyBtn_->isEnabled()); // an edit makes it dirty
    QCOMPARE(spy.count(), 0);               // staged: nothing sent yet
    we.baroApplyBtn_->click();
    QCOMPARE(spy.count(), 1);
    QVERIFY(!we.baroApplyBtn_->isEnabled()); // clean until the next edit
    const vsim::BaroErrConfig c = we.baroConfig();
    QCOMPARE(c.noisePa, 3.0f);
    QCOMPARE(c.walkPaPerSqrtS, 0.25f);
    QCOMPARE(c.lagMs, 120.0f);
    QCOMPARE(c.rateHz, 25.0f);
    // An out-of-range value is clamped by the control, never carried through.
    we.baroNoise_->setValue(9999.0);
    we.baroApplyBtn_->click();
    QCOMPARE(we.baroConfig().noisePa, 500.0f);
  }

  void setBaroConfigSyncsWidgetsAndStaysClean() {
    WorldEditorWidget we;
    vsim::BaroErrConfig c;
    c.noisePa = 7.0f;
    c.lagMs = 200.0f;
    QSignalSpy spy(&we, &WorldEditorWidget::baroApplied);
    we.setBaroConfig(c);
    QCOMPARE(we.baroNoise_->value(), 7.0);
    QCOMPARE(we.baroLag_->value(), 200.0);
    QVERIFY(!we.baroApplyBtn_->isEnabled()); // a restore is not an edit
    QCOMPARE(spy.count(), 0);                // and sends nothing by itself
  }

  // The GPS section: its controls stop at the engine's limits (the numbers
  // tst_sitl_engine proves SimWorker accepts at the top and refuses beyond),
  // Apply is staged, and a restore is not an edit.
  void gpsSectionStagesAndAppliesWithinTheEnginesLimits() {
    WorldEditorWidget we;
    QCOMPARE(we.gpsRate_->minimum(), 1.0);
    QCOMPARE(we.gpsRate_->maximum(), 50.0);
    QCOMPARE(we.gpsPosNoise_->maximum(), 50.0);
    QCOMPARE(we.gpsVelNoise_->maximum(), 5.0);
    QCOMPARE(we.gpsLag_->maximum(), 1000.0);
    QCOMPARE(we.gpsSats_->minimum(), 4.0);
    QCOMPARE(we.gpsSats_->maximum(), 32.0);
    QVERIFY(!we.gpsApplyBtn_->isEnabled()); // clean at start
    QSignalSpy spy(&we, &WorldEditorWidget::gpsApplied);
    we.gpsEnable_->setChecked(true);
    we.gpsRate_->setValue(5.0);
    we.gpsPosNoise_->setValue(1.5);
    we.gpsVelNoise_->setValue(0.2);
    we.gpsLag_->setValue(120.0);
    we.gpsSats_->setValue(9.0);
    QVERIFY(we.gpsApplyBtn_->isEnabled());
    QCOMPARE(spy.count(), 0); // staged: nothing sent yet
    we.gpsApplyBtn_->click();
    QCOMPARE(spy.count(), 1);
    QVERIFY(!we.gpsApplyBtn_->isEnabled());
    const vsim::GpsConfig c = we.gpsConfig();
    QVERIFY(c.enabled);
    QCOMPARE(c.rateHz, 5.0f);
    QCOMPARE(c.posNoiseM, 1.5f);
    QCOMPARE(c.velNoiseMps, 0.2f);
    QCOMPARE(c.lagMs, 120.0f);
    QCOMPARE(c.sats, 9);
    // Out of range is clamped by the control, never carried through.
    we.gpsRate_->setValue(9999.0);
    we.gpsApplyBtn_->click();
    QCOMPARE(we.gpsConfig().rateHz, 50.0f);
    // Even the checkbox alone is an edit.
    we.gpsEnable_->setChecked(false);
    QVERIFY(we.gpsApplyBtn_->isEnabled());
  }

  void setGpsConfigSyncsWidgetsAndStaysClean() {
    WorldEditorWidget we;
    vsim::GpsConfig c;
    c.enabled = true;
    c.rateHz = 8.0f;
    c.sats = 14;
    QSignalSpy spy(&we, &WorldEditorWidget::gpsApplied);
    we.setGpsConfig(c);
    QVERIFY(we.gpsEnable_->isChecked());
    QCOMPARE(we.gpsRate_->value(), 8.0);
    QCOMPARE(we.gpsSats_->value(), 14.0);
    QVERIFY(!we.gpsApplyBtn_->isEnabled()); // a restore is not an edit
    QCOMPARE(spy.count(), 0);               // and sends nothing by itself
  }

  // The receiver fault is an event: each button asks once, nothing is staged,
  // and ending it asks for mode None.
  void gpsFaultIsRequestedAtOnceAndEndsWithModeNone() {
    WorldEditorWidget we;
    QSignalSpy spy(&we, &WorldEditorWidget::gpsGlitchRequested);
    QCOMPARE(we.glitchN_->maximum(), 100000.0);
    QCOMPARE(we.glitchN_->minimum(), -100000.0);
    QCOMPARE(we.glitchDur_->maximum(), 3600.0);
    we.glitchN_->setValue(30.0);
    we.glitchE_->setValue(-40.0);
    we.glitchDur_->setValue(20.0);
    QCOMPARE(spy.count(), 0); // editing does not send
    we.glitchSendBtn_->click();
    QCOMPARE(spy.count(), 1);
    QCOMPARE(we.gpsGlitchConfig().mode, vsim::GpsGlitchMode::Offset);
    QCOMPARE(we.gpsGlitchConfig().offsetN, 30.0f);
    QCOMPARE(we.gpsGlitchConfig().offsetE, -40.0f);
    QCOMPARE(we.gpsGlitchConfig().durationS, 20.0f);
    we.glitchMode_->setCurrentIndex(we.glitchMode_->findData(
        static_cast<int>(vsim::GpsGlitchMode::Dropout)));
    QVERIFY(!we.glitchN_->isEnabled()); // an offset means nothing for a dropout
    we.glitchSendBtn_->click();
    QCOMPARE(we.gpsGlitchConfig().mode, vsim::GpsGlitchMode::Dropout);
    we.glitchClearBtn_->click();
    QCOMPARE(spy.count(), 3);
    QCOMPARE(we.gpsGlitchConfig().mode, vsim::GpsGlitchMode::None);
  }

  void theIgnoredMessageCountShowsOnlyWhenNonZero() {
    WorldEditorWidget we;
    // The label's own state: the section holding it starts collapsed, so what
    // is on screen depends on that too.
    QVERIFY(we.engineIgnored_->isHidden());
    we.setEngineIgnoredCount(3);
    QVERIFY(!we.engineIgnored_->isHidden());
    QVERIFY(we.engineIgnored_->text().contains("3"));
    we.setEngineIgnoredCount(0);
    QVERIFY(we.engineIgnored_->isHidden());
  }

  void setConfigRestoresWidgets() {
    WorldEditorWidget we;
    vsim::WorldConfig w;
    QVERIFY(vsim::applyWorldPreset(w, "forest", 5));
    we.setConfig(w);
    QCOMPARE(we.procBiome_->currentData().toString(), QString("endless"));
    flush(we); // unchanged id/seed: keeps everything
    QCOMPARE(we.config().proceduralBiome, QString("forest"));
    QCOMPARE(we.config().obstacles.size(), w.obstacles.size());
  }
};

QTEST_MAIN(TstWorldEditor)
#include "tst_worldeditor.moc"

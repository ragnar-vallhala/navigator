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
#include "WorldEditorWidget.h"

#include "../../core/ui/Buttons.h"
#include "CollapsibleSection.h"

#include "../../core/Theme.h"
#include "../../vsim/ProceduralWorld.h"
#include "core/ui/ButtonIcons.h"

#include <QAbstractSpinBox>
#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QInputDialog>
#include <QLineEdit>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QListWidget>
#include <QMessageBox>
#include <QPushButton>
#include <QSignalBlocker>
#include <QRandomGenerator>
#include <QSpinBox>
#include <QTimer>
#include <QVBoxLayout>

namespace {
QDoubleSpinBox *spin(double lo, double hi, int decimals, double step,
                     double val, const QString &suffix = QString()) {
  auto *s = new QDoubleSpinBox();
  s->setRange(lo, hi);
  s->setDecimals(decimals);
  s->setSingleStep(step);
  s->setValue(val);
  if (!suffix.isEmpty())
    s->setSuffix(suffix);
  s->setButtonSymbols(QAbstractSpinBox::UpDownArrows);
  return s;
}

const QString kUserPrefix = QStringLiteral("user:");

vsim::UserPresetStore userPresetStore() {
  vsim::UserPresetStore st;
  QStringList reserved;
  for (const auto &p : vsim::worldPresetList())
    reserved << p.first << p.second;
  st.setReserved(vsim::UserPresetStore::Kind::World, reserved);
  return st;
}

QJsonObject vec3ToJson(const QVector3D &v) {
  return QJsonObject{{"x", v.x()}, {"y", v.y()}, {"z", v.z()}};
}
QVector3D vec3FromJson(const QJsonValue &v, const QVector3D &def) {
  if (!v.isObject())
    return def;
  const QJsonObject o = v.toObject();
  return QVector3D(o.value("x").toDouble(def.x()),
                   o.value("y").toDouble(def.y()),
                   o.value("z").toDouble(def.z()));
}

QJsonObject worldToJson(const vsim::WorldConfig &w) {
  QJsonObject root;
  root["format"] = "vayu-world";
  root["version"] = 2;
  root["gravity"] = w.gravity;
  root["ground_z"] = w.ground_z;
  root["restitution"] = w.restitution;
  root["linear_drag"] = w.linear_drag;
  root["angular_drag"] = w.angular_drag;
  root["ground_right_gain"] = w.ground_right_gain;
  root["ground_right_damp"] = w.ground_right_damp;
  root["world_mesh_path"] = w.worldMeshPath;
  root["world_scale"] = w.worldScale;
  root["world_up_axis"] = w.worldUpAxis;
  root["world_mesh_restitution"] = w.worldMeshRestitution;
  root["world_mesh_double_sided"] = w.worldMeshDoubleSided;
  root["world_mesh_offset"] = vec3ToJson(w.worldMeshOffset);
  QJsonArray obs;
  for (const vsim::Obstacle &o : w.obstacles) {
    QJsonObject jo{{"type", o.type},
                   {"pos", vec3ToJson(o.pos)},
                   {"size", vec3ToJson(o.size)},
                   {"rotate", vec3ToJson(o.rotate)},
                   {"restitution", o.restitution}};
    if (o.style != 0) // look only; omitted for plain shapes (old files unchanged)
      jo["style"] = o.style;
    obs.append(jo);
  }
  root["obstacles"] = obs;
  if (!w.proceduralBiome.isEmpty()) {
    root["procedural"] =
        QJsonObject{{"biome", w.proceduralBiome},
                    {"seed", static_cast<double>(w.proceduralSeed)},
                    {"size_m", w.proceduralSizeM},
                    {"resolution", w.proceduralResolution},
                    {"height_m", w.field.heightM},
                    {"feature_m", w.field.featureM},
                    {"mountain_mix", w.field.mountainMix},
                    {"max_slope", w.field.maxSlope},
                    {"ridge_soft", w.field.ridgeSoft},
                    {"preset", w.worldPreset},
                    {"shape", w.field.shape},
                    {"palette", w.field.palette},
                    {"mountain_bias", w.field.mountainBias},
                    {"flat_radius_m", w.field.flatRadiusM},
                    {"relief_m", w.field.reliefM},
                    {"col_brown", w.field.colBrownT},
                    {"col_rock", w.field.colRockT},
                    {"col_snow", w.field.colSnowT},
                    {"col_slope", w.field.colSlopeT},
                    {"grass_spacing", w.flora.spacing},
                    {"grass_max_frac", w.flora.grassMaxFrac},
                    {"grass_slope_lo", w.flora.slopeLo},
                    {"grass_slope_hi", w.flora.slopeHi},
                    {"flower_frac", w.flora.flowerFrac},
                    {"blades_per_cell", w.flora.bladesPerCell},
                    {"blade_height_mean", w.flora.heightMean},
                    {"blade_height_dev", w.flora.heightStdDev},
                    {"look_sun_intensity", w.look.sunIntensity},
                    {"look_ambient_strength", w.look.ambientStrength},
                    {"look_brightness", w.look.brightness},
                    {"look_tip_warmth", w.look.tipWarmth},
                    {"look_backlight", w.look.backlight},
                    {"look_sheen", w.look.sheen},
                    {"look_vein_strength", w.look.veinStrength},
                    {"look_root_darkness", w.look.rootDarkness},
                    {"look_face_camera_frac", w.look.faceCameraFrac}};
  }
  return root;
}

vsim::WorldConfig worldFromJson(const QJsonObject &root) {
  vsim::WorldConfig w; // defaults fill anything missing
  w.gravity = root.value("gravity").toDouble(w.gravity);
  w.ground_z = root.value("ground_z").toDouble(w.ground_z);
  w.restitution = root.value("restitution").toDouble(w.restitution);
  w.linear_drag = root.value("linear_drag").toDouble(w.linear_drag);
  w.angular_drag = root.value("angular_drag").toDouble(w.angular_drag);
  w.ground_right_gain =
      root.value("ground_right_gain").toDouble(w.ground_right_gain);
  w.ground_right_damp =
      root.value("ground_right_damp").toDouble(w.ground_right_damp);
  w.worldMeshPath = root.value("world_mesh_path").toString(w.worldMeshPath);
  w.worldScale = root.value("world_scale").toDouble(w.worldScale);
  w.worldUpAxis = root.value("world_up_axis").toInt(w.worldUpAxis);
  w.worldMeshRestitution =
      root.value("world_mesh_restitution").toDouble(w.worldMeshRestitution);
  w.worldMeshDoubleSided =
      root.value("world_mesh_double_sided").toBool(w.worldMeshDoubleSided);
  w.worldMeshOffset =
      vec3FromJson(root.value("world_mesh_offset"), w.worldMeshOffset);
  for (const QJsonValue &v : root.value("obstacles").toArray()) {
    const QJsonObject o = v.toObject();
    vsim::Obstacle ob;
    ob.type = o.value("type").toInt(ob.type);
    ob.pos = vec3FromJson(o.value("pos"), ob.pos);
    ob.size = vec3FromJson(o.value("size"), ob.size);
    ob.rotate = vec3FromJson(o.value("rotate"), ob.rotate);
    ob.restitution = o.value("restitution").toDouble(ob.restitution);
    ob.style = o.value("style").toInt(ob.style);
    w.obstacles.push_back(ob);
  }
  const QJsonObject pg = root.value("procedural").toObject();
  w.proceduralBiome = pg.value("biome").toString(w.proceduralBiome);
  // The finite "meadow" arena is gone: old saves stream as the endless biome
  // and keep the meadow ground cover (palette set below, 0 = not chosen).
  const bool legacyMeadow = w.proceduralBiome.compare(
                                QStringLiteral("meadow"),
                                Qt::CaseInsensitive) == 0;
  if (legacyMeadow)
    w.proceduralBiome = QStringLiteral("endless");
  w.proceduralSeed = static_cast<quint32>(
      pg.value("seed").toDouble(static_cast<double>(w.proceduralSeed)));
  w.proceduralSizeM = pg.value("size_m").toDouble(w.proceduralSizeM);
  w.proceduralResolution = pg.value("resolution").toInt(w.proceduralResolution);
  w.field.heightM = pg.value("height_m").toDouble(w.field.heightM);
  w.field.featureM = pg.value("feature_m").toDouble(w.field.featureM);
  w.field.mountainMix = pg.value("mountain_mix").toDouble(w.field.mountainMix);
  w.field.maxSlope = pg.value("max_slope").toDouble(w.field.maxSlope);
  w.field.ridgeSoft = pg.value("ridge_soft").toDouble(w.field.ridgeSoft);
  w.worldPreset = pg.value("preset").toString(w.worldPreset);
  w.field.shape = pg.value("shape").toInt(w.field.shape);
  w.field.palette = pg.value("palette").toInt(w.field.palette);
  if (legacyMeadow && w.field.palette == 0)
    w.field.palette = vsim::procgen::kPalMeadow;
  w.field.mountainBias =
      pg.value("mountain_bias").toDouble(w.field.mountainBias);
  w.field.flatRadiusM = pg.value("flat_radius_m").toDouble(w.field.flatRadiusM);
  w.field.reliefM = pg.value("relief_m").toDouble(0.0); // absent in old files
  w.field.colBrownT = pg.value("col_brown").toDouble(w.field.colBrownT);
  w.field.colRockT = pg.value("col_rock").toDouble(w.field.colRockT);
  w.field.colSnowT = pg.value("col_snow").toDouble(w.field.colSnowT);
  w.field.colSlopeT = pg.value("col_slope").toDouble(w.field.colSlopeT);
  w.flora.spacing = pg.value("grass_spacing").toDouble(w.flora.spacing);
  w.flora.grassMaxFrac =
      pg.value("grass_max_frac").toDouble(w.flora.grassMaxFrac);
  w.flora.slopeLo = pg.value("grass_slope_lo").toDouble(w.flora.slopeLo);
  w.flora.slopeHi = pg.value("grass_slope_hi").toDouble(w.flora.slopeHi);
  w.flora.flowerFrac = pg.value("flower_frac").toDouble(w.flora.flowerFrac);
  w.flora.bladesPerCell =
      pg.value("blades_per_cell").toDouble(w.flora.bladesPerCell);
  w.flora.heightMean =
      pg.value("blade_height_mean").toDouble(w.flora.heightMean);
  w.flora.heightStdDev =
      pg.value("blade_height_dev").toDouble(w.flora.heightStdDev);
  w.look.sunIntensity =
      pg.value("look_sun_intensity").toDouble(w.look.sunIntensity);
  w.look.ambientStrength =
      pg.value("look_ambient_strength").toDouble(w.look.ambientStrength);
  w.look.brightness = pg.value("look_brightness").toDouble(w.look.brightness);
  w.look.tipWarmth = pg.value("look_tip_warmth").toDouble(w.look.tipWarmth);
  w.look.backlight = pg.value("look_backlight").toDouble(w.look.backlight);
  w.look.sheen = pg.value("look_sheen").toDouble(w.look.sheen);
  w.look.veinStrength =
      pg.value("look_vein_strength").toDouble(w.look.veinStrength);
  w.look.rootDarkness =
      pg.value("look_root_darkness").toDouble(w.look.rootDarkness);
  w.look.faceCameraFrac =
      pg.value("look_face_camera_frac").toDouble(w.look.faceCameraFrac);
  return w;
}
} // namespace

WorldEditorWidget::WorldEditorWidget(QWidget *parent) : QWidget(parent) {
  buildUi();
  syncConfigToUi();
  syncWindToUi();
}

void WorldEditorWidget::buildUi() {
  auto *root = new QVBoxLayout(this);
  root->setContentsMargins(0, 0, 0, 0);
  root->setSpacing(6);

  // Terrain, Looks, Sky & weather, Objects (with the world source), then the
  // simulator-side models and physics, collapsed: most people only touch the
  // first four.
  applyTimer_ = new QTimer(this);
  applyTimer_->setSingleShot(true);
  applyTimer_->setInterval(300);
  connect(applyTimer_, &QTimer::timeout, this,
          &WorldEditorWidget::flushPendingApply);

  buildTerrainSection(root);
  buildLooksSection(root);
  buildWindSection(root);
  buildWorldMeshSection(root);
  buildObstacleSection(root);
  buildBaroSection(root);
  buildGpsSection(root);
  buildPhysicsSection(root);

  // -- Apply / Save / Load --
  {
    auto *row = new QHBoxLayout();
    auto *save = new ui::GhostButton(tr("Save…"), this);
    ui::setButtonIcon(save, ui::Icon::Save);
    save->setToolTip(tr("Export the world (environment + obstacles) to a "
                        "portable .vworld file."));
    auto *load = new ui::GhostButton(tr("Load…"), this);
    ui::setButtonIcon(load, ui::Icon::FolderOpen);
    load->setToolTip(tr("Import a .vworld file."));
    row->addWidget(save);
    row->addWidget(load);
    row->addStretch();
    auto *apply = new ui::SuccessButton(tr("Apply to Sim"), this);
    apply->setToolTip(tr("Push environment + aerodynamics to the simulator."));
    row->addWidget(apply);
    root->addLayout(row);
    connect(apply, &QPushButton::clicked, this, &WorldEditorWidget::onApply);
    connect(save, &QPushButton::clicked, this, &WorldEditorWidget::onSaveWorld);
    connect(load, &QPushButton::clicked, this, &WorldEditorWidget::onLoadWorld);

    fileStatus_ = new QLabel(this);
    fileStatus_->setStyleSheet(QString("color:%1; font-size:11px;")
                                   .arg(Theme::hex(Theme::kTextMuted)));
    root->addWidget(fileStatus_);
  }

  root->addStretch();
}

void WorldEditorWidget::buildPhysicsSection(QVBoxLayout *root) {
  auto *sec = new CollapsibleSection(tr("Physics"), this, /*expanded=*/false);
  auto *body = new QWidget();
  auto *form = new QFormLayout(body);
  gravity_ = spin(0.0, 30.0, 2, 0.1, cfg_.gravity, QStringLiteral(" m/s²"));
  groundZ_ = spin(-50.0, 50.0, 2, 0.1, cfg_.ground_z, QStringLiteral(" m"));
  rest_ = spin(0.0, 1.0, 2, 0.05, cfg_.restitution);
  linDrag_ =
      spin(0.0, 5.0, 3, 0.01, cfg_.linear_drag, QStringLiteral(" N·s/m"));
  angDrag_ =
      spin(0.0, 1.0, 4, 0.001, cfg_.angular_drag, QStringLiteral(" N·m·s"));
  rightGain_ = spin(0.0, 200.0, 1, 1.0, cfg_.ground_right_gain);
  rightGain_->setToolTip(tr("How hard a tipped airframe topples to level on "
                            "the ground (0 = stays as it lands)."));
  rightDamp_ = spin(0.0, 50.0, 1, 0.5, cfg_.ground_right_damp);
  rightDamp_->setToolTip(tr("Damping of the righting rotation (higher = "
                            "settles flatter, less overshoot)."));
  form->addRow(tr("Gravity:"), gravity_);
  form->addRow(tr("Ground Z (NED):"), groundZ_);
  form->addRow(tr("Restitution:"), rest_);
  form->addRow(tr("Linear drag:"), linDrag_);
  form->addRow(tr("Angular drag:"), angDrag_);
  form->addRow(tr("Ground righting gain:"), rightGain_);
  form->addRow(tr("Ground righting damp:"), rightDamp_);
  sec->setContentWidget(body);
  root->addWidget(sec);
}

void WorldEditorWidget::setObstacleAsker(
    std::function<ObstacleChoice(int)> ask) {
  askObstacles_ = std::move(ask);
}

void WorldEditorWidget::buildTerrainSection(QVBoxLayout *root) {
  auto *sec = new CollapsibleSection(tr("Terrain"), this, /*expanded=*/true);
  auto *body = new QWidget();
  auto *col = new QVBoxLayout(body);

  procPreset_ = new QComboBox(body);
  procPreset_->addItem(tr("Custom"), QString());
  for (const auto &p : vsim::worldPresetList())
    procPreset_->addItem(p.second, p.first);
  builtinPresetCount_ = procPreset_->count();
  procPreset_->setToolTip(
      tr("One-click worlds, all generated from the Seed below (same seed -> "
         "same world). Racing, yard and forest also place gates, boxes or "
         "trees that the simulator collides with. If you have placed "
         "obstacles yourself you are asked before they are replaced."));
  resetBtn_ = new ui::GhostButton(tr("Reset"), body);
  ui::setButtonIcon(resetBtn_, ui::Icon::Reset);
  resetBtn_->setToolTip(tr("Put the terrain knobs back to the preset's own "
                           "values (your obstacles are kept)."));
  resetBtn_->setEnabled(false);

  procSeed_ = new QSpinBox(body);
  procSeed_->setRange(0, 2147483647);
  procSeed_->setValue(static_cast<int>(cfg_.proceduralSeed));
  procSeed_->setToolTip(tr("Random seed: the same seed gives the same world."));
  diceBtn_ = new ui::GhostButton(tr("New seed"), body);
  ui::setButtonIcon(diceBtn_, ui::Icon::Dice);
  diceBtn_->setToolTip(tr("Pick a random seed and rebuild the world."));
  undoBtn_ = new ui::GhostButton(tr("Undo"), body);
  ui::setButtonIcon(undoBtn_, ui::Icon::Undo);
  undoBtn_->setToolTip(tr("Go back one step after a preset or seed change."));
  undoBtn_->setEnabled(false);

  auto *form = new QFormLayout();
  {
    auto *row = new QHBoxLayout();
    row->addWidget(procPreset_, 1);
    row->addWidget(resetBtn_);
    form->addRow(tr("World:"), row);
  }
  {
    auto *row = new QHBoxLayout();
    row->addWidget(procSeed_, 1);
    row->addWidget(diceBtn_);
    row->addWidget(undoBtn_);
    form->addRow(tr("Seed:"), row);
  }
  {
    // Saved worlds: listed in the preset picker after the built-ins.
    auto *prow = new QHBoxLayout();
    savePresetBtn_ = new ui::GhostButton(tr("Save as preset…"), body);
    ui::setButtonIcon(savePresetBtn_, ui::Icon::Save);
    savePresetBtn_->setToolTip(
        tr("Save the current world under a name; it is then listed in the "
           "World picker after the built-ins."));
    delPresetBtn_ = new ui::GhostButton(tr("Delete preset"), body);
    ui::setButtonIcon(delPresetBtn_, ui::Icon::Trash);
    delPresetBtn_->setToolTip(
        tr("Delete the selected user preset (built-in presets cannot be "
           "deleted)."));
    prow->addWidget(savePresetBtn_);
    prow->addWidget(delPresetBtn_);
    prow->addStretch();
    form->addRow(QString(), prow);
    connect(savePresetBtn_, &QPushButton::clicked, this,
            &WorldEditorWidget::onSavePreset);
    connect(delPresetBtn_, &QPushButton::clicked, this,
            &WorldEditorWidget::onDeletePreset);
    connect(procPreset_, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, [this] { updatePresetButtons(); });
    refreshUserPresets(QString());
  }
  col->addLayout(form);

  connect(procPreset_, QOverload<int>::of(&QComboBox::currentIndexChanged),
          this, [this](int) {
            if (procSyncing_)
              return;
            const QString id = procPreset_->currentData().toString();
            if (id.startsWith(kUserPrefix)) {
              const QString name = id.mid(kUserPrefix.size());
              QJsonObject obj;
              if (!userPresetStore().load(vsim::UserPresetStore::Kind::World,
                                          name, &obj)) {
                if (fileStatus_)
                  fileStatus_->setText(
                      tr("Could not load preset \"%1\".").arg(name));
                refreshUserPresets(QString()); // vanished or corrupt
                return;
              }
              if (pending_)
                flushPendingApply(); // a pending edit is applied, never dropped
              ObstacleChoice choice = ObstacleChoice::Replace;
              if (obstaclesAreTheirs())
                choice = askAboutObstacles();
              if (choice == ObstacleChoice::Cancel) {
                syncProcToUi(); // show what is applied
                return;
              }
              const QVector<vsim::Obstacle> mine = cfg_.obstacles;
              const vsim::WorldConfig prev = applied_;
              loadWorldObject(obj); // same path as Load...
              if (choice == ObstacleChoice::Keep) {
                cfg_.obstacles = mine;
                obstaclesEdited_ = !mine.isEmpty();
                refreshObstacleList();
                emit obstaclesChanged();
                markApplied();
              }
              undoCfg_ = prev;
              haveUndo_ = true;
              if (undoBtn_)
                undoBtn_->setEnabled(true);
              procSyncing_ = true;  // setConfig showed Custom; show the preset
              const int i = procPreset_->findData(id);
              procPreset_->setCurrentIndex(i < 0 ? 0 : i);
              procSyncing_ = false;
              updatePresetButtons();
              if (fileStatus_)
                fileStatus_->setText(tr("Loaded preset \"%1\" (%2 obstacles)")
                                         .arg(name)
                                         .arg(cfg_.obstacles.size()));
              return;
            }
            if (id.isEmpty()) {
              cfg_.worldPreset.clear();
              modified_ = false;
              refreshModifiedMark();
              return;
            }
            if (!pickPreset(id))
              syncProcToUi(); // cancelled or unknown: show what is applied
          });
  connect(procSeed_, QOverload<int>::of(&QSpinBox::valueChanged), this,
          [this](int v) {
            if (procSyncing_)
              return;
            cfg_.proceduralSeed = static_cast<quint32>(v);
            scheduleApply();
          });
  connect(diceBtn_, &QPushButton::clicked, this, [this] {
    procSeed_->setValue(
        static_cast<int>(QRandomGenerator::global()->bounded(1u, 2147483647u)));
  });
  connect(resetBtn_, &QPushButton::clicked, this,
          &WorldEditorWidget::resetToPreset);
  connect(undoBtn_, &QPushButton::clicked, this,
          &WorldEditorWidget::undoLastChange);

  // The four terrain knobs, collapsed: only what the chosen world uses matters.
  auto *adj = new CollapsibleSection(tr("Adjust terrain"), body,
                                     /*expanded=*/false);
  auto *adjBody = new QWidget();
  auto *f = new QFormLayout(adjBody);
  addKnob(f, tr("Peak height:"), 0.5, 250, 0, 5, &cfg_.field.heightM, tr(" m"));
  addKnob(f, tr("Feature size:"), 40, 800, 0, 10, &cfg_.field.featureM,
          tr(" m"));
  mountainsSpin_ =
      addKnob(f, tr("Mountains:"), 0, 1, 2, 0.05, &cfg_.field.mountainMix, {});
  addKnob(f, tr("Max slope (rise/run):"), 0.2, 8.0, 2, 0.1, &cfg_.field.maxSlope,
          {});
  adj->setContentWidget(adjBody);
  col->addWidget(adj);

  auto *note = new QLabel(
      tr("Edits apply live. Picking a world asks before it replaces "
         "obstacles you placed."),
      body);
  note->setWordWrap(true);
  note->setStyleSheet(
      QString("color:%1; font-size:11px;").arg(Theme::hex(Theme::kTextMuted)));
  col->addWidget(note);

  sec->setContentWidget(body);
  root->addWidget(sec);
}

QDoubleSpinBox *WorldEditorWidget::addKnob(QFormLayout *form,
                                           const QString &label, double lo,
                                           double hi, int dec, double step,
                                           float *ref, const QString &suffix) {
  QDoubleSpinBox *s = spin(lo, hi, dec, step, *ref, suffix);
  form->addRow(label, s);
  connect(s, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this,
          [this, ref](double v) {
            if (procSyncing_)
              return;
            *ref = static_cast<float>(v);
            // A hand-tuned preset stays that preset, marked as modified when a
            // terrain knob really differs (the same test as after a reload).
            modified_ = terrainKnobsModified();
            refreshModifiedMark();
            scheduleApply();
          });
  procKnobSyncers_.push_back([s, ref] { s->setValue(*ref); });
  procKnobSpins_.push_back(s);
  return s;
}

void WorldEditorWidget::scheduleApply() {
  pending_ = true;
  if (undoBtn_)
    undoBtn_->setEnabled(true);
  if (applyTimer_)
    applyTimer_->start();
}

// What the old Generate button did, run after the pause: a changed preset or
// seed re-rolls the preset; otherwise the knob edits and obstacles are kept.
void WorldEditorWidget::flushPendingApply() {
  if (applyTimer_)
    applyTimer_->stop();
  if (procSeed_)
    cfg_.proceduralSeed = static_cast<quint32>(procSeed_->value());
  if (pending_) { // every edit is one undo step, from the last applied state
    pending_ = false;
    recordUndo();
  }
  if (vsim::procgen::presetNeedsReapply(
          lastPreset_.toStdString(), lastPresetSeed_,
          cfg_.worldPreset.toStdString(), cfg_.proceduralSeed)) {
    // Same preset, new seed: re-roll the terrain and the preset's own
    // obstacles; if any obstacle was edited by hand the whole list is kept.
    const QVector<vsim::Obstacle> mine = cfg_.obstacles;
    const bool keepMine = obstaclesEdited_;
    if (vsim::applyWorldPreset(cfg_, cfg_.worldPreset, cfg_.proceduralSeed)) {
      if (keepMine)
        cfg_.obstacles = mine;
      modified_ = false;
      syncConfigToUi();
      emit obstaclesChanged();
    }
  } else {
    lastPreset_ = cfg_.worldPreset; // knob edits only: nothing to re-roll
    lastPresetSeed_ = cfg_.proceduralSeed;
  }
  refreshModifiedMark();
  markApplied();
  if (cfg_.proceduralBiome.isEmpty())
    return; // a mesh world: terrain knobs do not apply
  emit worldMeshChanged();
}

void WorldEditorWidget::recordUndo() {
  undoCfg_ = applied_;
  haveUndo_ = true;
  if (undoBtn_)
    undoBtn_->setEnabled(true);
}

void WorldEditorWidget::markApplied() { applied_ = cfg_; }

void WorldEditorWidget::noteObstacleEdit() {
  obstaclesEdited_ = true;
  recordUndo();
  // Only the obstacles are applied by this edit; a knob edit still waiting for
  // its pause is not.
  applied_.obstacles = cfg_.obstacles;
}

// Undo covers the terrain and the obstacles only: physics, world-mesh and the
// other sections have their own Apply and are never rolled back from here.
static void restoreTerrain(vsim::WorldConfig &dst, const vsim::WorldConfig &src) {
  dst.proceduralBiome = src.proceduralBiome;
  dst.proceduralSeed = src.proceduralSeed;
  dst.proceduralSizeM = src.proceduralSizeM;
  dst.proceduralResolution = src.proceduralResolution;
  dst.worldPreset = src.worldPreset;
  dst.field = src.field;
  dst.flora = src.flora;
  dst.look = src.look;
  dst.obstacles = src.obstacles;
}

static bool sameObstacles(const QVector<vsim::Obstacle> &a,
                          const QVector<vsim::Obstacle> &b) {
  if (a.size() != b.size())
    return false;
  for (int i = 0; i < a.size(); ++i)
    if (a[i].type != b[i].type || a[i].pos != b[i].pos ||
        a[i].size != b[i].size || a[i].rotate != b[i].rotate ||
        a[i].restitution != b[i].restitution || a[i].style != b[i].style)
      return false;
  return true;
}

// Whether the obstacles were hand-edited and a knob differs from the preset is
// read from the config itself, so it survives Load, Undo and a restart.
const vsim::WorldConfig *WorldEditorWidget::presetRef() {
  const QString id = cfg_.worldPreset;
  if (id.isEmpty() || id.startsWith(kUserPrefix))
    return nullptr;
  if (id != presetRefId_ || cfg_.proceduralSeed != presetRefSeed_) {
    presetRef_ = vsim::WorldConfig();
    presetRefOk_ = vsim::applyWorldPreset(presetRef_, id, cfg_.proceduralSeed);
    presetRefId_ = id;
    presetRefSeed_ = cfg_.proceduralSeed;
  }
  return presetRefOk_ ? &presetRef_ : nullptr;
}

// Only the four terrain knobs count: Looks edits never mark a world modified.
bool WorldEditorWidget::terrainKnobsModified() {
  const vsim::WorldConfig *ref = presetRef();
  return ref && (cfg_.field.heightM != ref->field.heightM ||
                 cfg_.field.featureM != ref->field.featureM ||
                 cfg_.field.mountainMix != ref->field.mountainMix ||
                 cfg_.field.maxSlope != ref->field.maxSlope);
}

void WorldEditorWidget::recomputeEditMarks() {
  const vsim::WorldConfig *ref = presetRef();
  obstaclesEdited_ =
      ref ? !sameObstacles(cfg_.obstacles, ref->obstacles)
          : !cfg_.obstacles.isEmpty();
  modified_ = terrainKnobsModified();
}

// A dune world (Desert) never reads Mountains; every other world reads all four.
void WorldEditorWidget::updateKnobVisibility() {
  if (!mountainsSpin_)
    return;
  const bool show = cfg_.field.shape != 1;
  mountainsSpin_->setVisible(show);
  if (auto *form = qobject_cast<QFormLayout *>(
          mountainsSpin_->parentWidget()->layout()))
    if (QWidget *l = form->labelForField(mountainsSpin_))
      l->setVisible(show);
}

void WorldEditorWidget::undoLastChange() {
  if (pending_) { // an edit still waiting for its pause: take that back
    vsim::WorldConfig back = cfg_;
    restoreTerrain(back, applied_);
    if (applyTimer_)
      applyTimer_->stop();
    setConfig(back); // also clears pending_
    if (undoBtn_)
      undoBtn_->setEnabled(haveUndo_);
    return;
  }
  if (!haveUndo_)
    return;
  vsim::WorldConfig back = cfg_;
  restoreTerrain(back, undoCfg_);
  haveUndo_ = false;
  if (undoBtn_)
    undoBtn_->setEnabled(false);
  if (applyTimer_)
    applyTimer_->stop();
  pending_ = false;
  setConfig(back);
  emit obstaclesChanged();
  emit worldMeshChanged();
}

bool WorldEditorWidget::obstaclesAreTheirs() const {
  // Obstacles the user placed or edited are theirs. A preset's own obstacles
  // (nothing hand-edited since) are replaced without asking.
  return !cfg_.obstacles.isEmpty() &&
         (cfg_.worldPreset.isEmpty() || obstaclesEdited_);
}

WorldEditorWidget::ObstacleChoice WorldEditorWidget::askAboutObstacles() {
  const int n = static_cast<int>(cfg_.obstacles.size());
  if (askObstacles_)
    return askObstacles_(n);
  QMessageBox box(this);
  box.setIcon(QMessageBox::Question);
  box.setWindowTitle(tr("Replace obstacles?"));
  box.setText(tr("You have %n obstacle(s) placed. The new world brings "
                 "its own.",
                 nullptr, n));
  QPushButton *rep = box.addButton(tr("Replace them"), QMessageBox::AcceptRole);
  QPushButton *keep = box.addButton(tr("Keep mine"), QMessageBox::ActionRole);
  box.addButton(QMessageBox::Cancel);
  box.exec();
  return box.clickedButton() == rep    ? ObstacleChoice::Replace
         : box.clickedButton() == keep ? ObstacleChoice::Keep
                                       : ObstacleChoice::Cancel;
}

bool WorldEditorWidget::pickPreset(const QString &id) {
  // A pending seed or knob edit is applied first, so Cancel never drops it.
  if (pending_)
    flushPendingApply();
  const ObstacleChoice choice =
      obstaclesAreTheirs() ? askAboutObstacles() : ObstacleChoice::Replace;
  if (choice == ObstacleChoice::Cancel)
    return false;
  const vsim::WorldConfig before = cfg_;
  const QVector<vsim::Obstacle> mine = cfg_.obstacles;
  if (procSeed_)
    cfg_.proceduralSeed = static_cast<quint32>(procSeed_->value());
  if (!vsim::applyWorldPreset(cfg_, id, cfg_.proceduralSeed)) {
    cfg_ = before;
    return false;
  }
  recordUndo();
  cfg_.worldPreset = id;
  modified_ = false;
  obstaclesEdited_ = false;
  if (choice == ObstacleChoice::Keep) {
    cfg_.obstacles = mine;
    obstaclesEdited_ = !mine.isEmpty();
  }
  syncConfigToUi();
  markApplied();
  emit obstaclesChanged();
  emit worldMeshChanged();
  return true;
}

void WorldEditorWidget::resetToPreset() {
  if (pending_)
    flushPendingApply();
  if (cfg_.worldPreset.isEmpty() || !modified_)
    return;
  recordUndo();
  const QVector<vsim::Obstacle> mine = cfg_.obstacles; // terrain only
  if (!vsim::applyWorldPreset(cfg_, cfg_.worldPreset, cfg_.proceduralSeed))
    return;
  cfg_.obstacles = mine;
  modified_ = false;
  syncConfigToUi();
  markApplied();
  emit worldMeshChanged();
}

// "<World> (modified)" on the picked world once a knob differs, plus Reset.
void WorldEditorWidget::refreshModifiedMark() {
  if (resetBtn_)
    resetBtn_->setEnabled(modified_ && !cfg_.worldPreset.isEmpty());
  if (!procPreset_)
    return;
  const QSignalBlocker b(procPreset_);
  const auto list = vsim::worldPresetList();
  for (int i = 1; i < builtinPresetCount_ && i - 1 < list.size(); ++i)
    procPreset_->setItemText(i, list[i - 1].second); // clear stale marks
  if (modified_) {
    const int i = procPreset_->findData(cfg_.worldPreset);
    if (i > 0 && i < builtinPresetCount_)
      procPreset_->setItemText(i, tr("%1 (modified)").arg(procPreset_->itemText(i)));
  }
}

void WorldEditorWidget::buildWindSection(QVBoxLayout *root) {
  auto *sec =
      new CollapsibleSection(tr("Sky & weather"), this, /*expanded=*/false);
  auto *body = new QWidget();
  auto *col = new QVBoxLayout(body);

  auto *form = new QFormLayout();
  windEnable_ = new QCheckBox(tr("Enable wind"), body);
  windN_ = spin(-50.0, 50.0, 2, 0.5, wind_.steady.x(), QStringLiteral(" m/s"));
  windE_ = spin(-50.0, 50.0, 2, 0.5, wind_.steady.y(), QStringLiteral(" m/s"));
  windD_ = spin(-50.0, 50.0, 2, 0.5, wind_.steady.z(), QStringLiteral(" m/s"));
  gustAmp_ = spin(0.0, 50.0, 2, 0.5, wind_.gustAmp, QStringLiteral(" m/s"));
  gustPeriod_ =
      spin(0.0, 120.0, 1, 0.5, wind_.gustPeriod, QStringLiteral(" s"));
  turbSigma_ = spin(0.0, 20.0, 2, 0.1, wind_.turbSigma, QStringLiteral(" m/s"));
  gustPeriod_->setToolTip(tr("Gust period; 0 disables the gust."));
  turbSigma_->setToolTip(
      tr("Dryden turbulence RMS intensity; 0 = smooth wind."));

  windPreset_ = new QComboBox(body);
  windPreset_->addItem(tr("Custom"), QString());
  for (const auto &p : vsim::windPresetList())
    windPreset_->addItem(p.second, p.first);
  windPreset_->setToolTip(
      tr("Fill the fields below from a preset (calm ~1 m/s, breezy ~4 m/s "
         "with light gusts, gusty ~6 m/s with strong gusts); the heading comes "
         "from the world seed. Press Apply to Sim to push it."));
  connect(windPreset_, QOverload<int>::of(&QComboBox::currentIndexChanged),
          this, [this](int) {
            if (windSyncing_)
              return;
            const QString id = windPreset_->currentData().toString();
            if (id.isEmpty())
              return;
            bool ok = false;
            const vsim::WindConfig w =
                vsim::windPresetConfig(id, cfg_.proceduralSeed, &ok);
            if (!ok)
              return;
            wind_ = w;
            syncWindToUi();
            if (windApplyBtn_)
              windApplyBtn_->setEnabled(true); // staged: user presses Apply
          });
  form->addRow(tr("Preset:"), windPreset_);
  form->addRow(windEnable_);
  form->addRow(tr("Steady N:"), windN_);
  form->addRow(tr("Steady E:"), windE_);
  form->addRow(tr("Steady D:"), windD_);
  form->addRow(tr("Gust amplitude:"), gustAmp_);
  form->addRow(tr("Gust period:"), gustPeriod_);
  form->addRow(tr("Turbulence σ:"), turbSigma_);
  col->addLayout(form);

  windReadout_ = new QLabel(tr("wind: —"), body);
  windReadout_->setStyleSheet(
      QString("color:%1; font-size:11px;").arg(Theme::hex(Theme::kTextMuted)));
  col->addWidget(windReadout_);

  {
    auto *row = new QHBoxLayout();
    row->addStretch();
    windApplyBtn_ = new ui::SuccessButton(tr("Apply to Sim"), body);
    windApplyBtn_->setToolTip(tr("Push the wind field to the simulator."));
    windApplyBtn_->setEnabled(false); // enabled when a value changes (dirty)
    row->addWidget(windApplyBtn_);
    col->addLayout(row);
    connect(windApplyBtn_, &QPushButton::clicked, this,
            &WorldEditorWidget::onApplyWind);
  }

  // Dirty tracking: any edit re-enables Apply (staged-apply UX, D2).
  auto markDirty = [this] {
    if (windSyncing_)
      return;
    if (windApplyBtn_)
      windApplyBtn_->setEnabled(true);
    if (windPreset_ && windPreset_->currentIndex() != 0) {
      const QSignalBlocker b(windPreset_); // edited by hand -> Custom
      windPreset_->setCurrentIndex(0);
    }
  };
  for (QDoubleSpinBox *s :
       {windN_, windE_, windD_, gustAmp_, gustPeriod_, turbSigma_})
    connect(s, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this,
            [markDirty](double) { markDirty(); });
  connect(windEnable_, &QCheckBox::toggled, this,
          [markDirty](bool) { markDirty(); });

  sec->setContentWidget(body);
  root->addWidget(sec);
}

void WorldEditorWidget::buildBaroSection(QVBoxLayout *root) {
  auto *sec = new CollapsibleSection(tr("Barometer error"), this,
                                     /*expanded=*/false);
  auto *body = new QWidget();
  auto *col = new QVBoxLayout(body);
  auto *form = new QFormLayout();
  // The ranges are the engine's own limits (it drops a message outside them), so
  // the controls cannot produce a value the sim would refuse.
  baroNoise_ = spin(0.0, 500.0, 1, 0.5, baro_.noisePa, QStringLiteral(" Pa"));
  baroWalk_ =
      spin(0.0, 50.0, 3, 0.05, baro_.walkPaPerSqrtS, QStringLiteral(" Pa/√s"));
  baroLag_ = spin(0.0, 2000.0, 0, 10.0, baro_.lagMs, QStringLiteral(" ms"));
  baroRate_ = spin(0.0, 1000.0, 0, 1.0, baro_.rateHz, QStringLiteral(" Hz"));
  baroRate_->setSpecialValueText(tr("every step"));
  baroNoise_->setToolTip(
      tr("White noise per reading, 1 sigma. About 12 Pa is one metre of height."));
  baroWalk_->setToolTip(
      tr("A random-walk offset that wanders rather than ramps."));
  baroLag_->setToolTip(tr("First-order response time constant."));
  baroRate_->setToolTip(
      tr("The part's output rate (sample-and-hold). 'every step' = a new "
         "reading each physics step."));
  form->addRow(tr("Noise:"), baroNoise_);
  form->addRow(tr("Drift:"), baroWalk_);
  form->addRow(tr("Lag:"), baroLag_);
  form->addRow(tr("Output rate:"), baroRate_);
  col->addLayout(form);
  {
    auto *row = new QHBoxLayout();
    row->addStretch();
    baroApplyBtn_ = new ui::SuccessButton(tr("Apply to Sim"), body);
    baroApplyBtn_->setToolTip(tr("Push the barometer error to the simulator."));
    baroApplyBtn_->setEnabled(false); // enabled when a value changes (dirty)
    row->addWidget(baroApplyBtn_);
    col->addLayout(row);
    connect(baroApplyBtn_, &QPushButton::clicked, this,
            &WorldEditorWidget::onApplyBaro);
  }
  for (QDoubleSpinBox *s : {baroNoise_, baroWalk_, baroLag_, baroRate_})
    connect(s, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this,
            [this](double) {
              if (!baroSyncing_ && baroApplyBtn_)
                baroApplyBtn_->setEnabled(true);
            });
  sec->setContentWidget(body);
  root->addWidget(sec);
}

void WorldEditorWidget::syncBaroToUi() {
  baroSyncing_ = true;
  if (baroNoise_)
    baroNoise_->setValue(baro_.noisePa);
  if (baroWalk_)
    baroWalk_->setValue(baro_.walkPaPerSqrtS);
  if (baroLag_)
    baroLag_->setValue(baro_.lagMs);
  if (baroRate_)
    baroRate_->setValue(baro_.rateHz);
  baroSyncing_ = false;
  if (baroApplyBtn_)
    baroApplyBtn_->setEnabled(false); // freshly synced = clean
}

void WorldEditorWidget::syncUiToBaro() {
  baro_.noisePa = static_cast<float>(baroNoise_->value());
  baro_.walkPaPerSqrtS = static_cast<float>(baroWalk_->value());
  baro_.lagMs = static_cast<float>(baroLag_->value());
  baro_.rateHz = static_cast<float>(baroRate_->value());
}

void WorldEditorWidget::onApplyBaro() {
  syncUiToBaro();
  if (baroApplyBtn_)
    baroApplyBtn_->setEnabled(false); // clean until next edit
  emit baroApplied();
}

void WorldEditorWidget::setBaroConfig(const vsim::BaroErrConfig &b) {
  baro_ = b;
  syncBaroToUi();
}

void WorldEditorWidget::buildGpsSection(QVBoxLayout *root) {
  auto *sec = new CollapsibleSection(tr("GPS receiver"), this,
                                     /*expanded=*/false);
  auto *body = new QWidget();
  auto *col = new QVBoxLayout(body);
  auto *form = new QFormLayout();
  // The ranges are the engine's own limits (it drops a message outside them), so
  // the controls cannot produce a value the sim would refuse.
  gpsEnable_ = new QCheckBox(tr("Model a GPS receiver"), body);
  gpsEnable_->setChecked(gps_.enabled);
  gpsEnable_->setToolTip(
      tr("Off: the engine reports no GPS and the firmware sees no fix."));
  gpsRate_ = spin(1.0, 50.0, 0, 1.0, gps_.rateHz, QStringLiteral(" Hz"));
  gpsPosNoise_ =
      spin(0.0, 50.0, 2, 0.1, gps_.posNoiseM, QStringLiteral(" m"));
  gpsVelNoise_ =
      spin(0.0, 5.0, 2, 0.05, gps_.velNoiseMps, QStringLiteral(" m/s"));
  gpsLag_ = spin(0.0, 1000.0, 0, 10.0, gps_.lagMs, QStringLiteral(" ms"));
  gpsSats_ = spin(4.0, 32.0, 0, 1.0, gps_.sats);
  gpsRate_->setToolTip(tr("Fix rate: a new report this many times a second."));
  gpsPosNoise_->setToolTip(tr("Position noise per report, 1 sigma."));
  gpsVelNoise_->setToolTip(tr("Velocity noise per report, 1 sigma."));
  gpsLag_->setToolTip(
      tr("How old a report is when it arrives (the receiver's latency)."));
  gpsSats_->setToolTip(tr("Satellites in use that the receiver reports."));
  form->addRow(gpsEnable_);
  form->addRow(tr("Fix rate:"), gpsRate_);
  form->addRow(tr("Position noise:"), gpsPosNoise_);
  form->addRow(tr("Velocity noise:"), gpsVelNoise_);
  form->addRow(tr("Latency:"), gpsLag_);
  form->addRow(tr("Satellites:"), gpsSats_);
  col->addLayout(form);
  {
    auto *row = new QHBoxLayout();
    row->addStretch();
    gpsApplyBtn_ = new ui::SuccessButton(tr("Apply to Sim"), body);
    gpsApplyBtn_->setToolTip(
        tr("Push the GPS receiver model to the simulator. A new setting also "
           "ends any receiver fault."));
    gpsApplyBtn_->setEnabled(false); // enabled when a value changes (dirty)
    row->addWidget(gpsApplyBtn_);
    col->addLayout(row);
    connect(gpsApplyBtn_, &QPushButton::clicked, this,
            &WorldEditorWidget::onApplyGps);
  }
  for (QDoubleSpinBox *s :
       {gpsRate_, gpsPosNoise_, gpsVelNoise_, gpsLag_, gpsSats_})
    connect(s, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this,
            [this](double) {
              if (!gpsSyncing_ && gpsApplyBtn_)
                gpsApplyBtn_->setEnabled(true);
            });
  connect(gpsEnable_, &QCheckBox::toggled, this, [this](bool) {
    if (!gpsSyncing_ && gpsApplyBtn_)
      gpsApplyBtn_->setEnabled(true);
  });

  // The receiver fault: an event, sent at once. It only has an effect while the
  // model above is on and applied.
  auto *fault = new QFormLayout();
  glitchMode_ = new QComboBox(body);
  glitchMode_->addItem(tr("Position jump"), static_cast<int>(vsim::GpsGlitchMode::Offset));
  glitchMode_->addItem(tr("Loss of fix"), static_cast<int>(vsim::GpsGlitchMode::Dropout));
  glitchMode_->addItem(tr("Frozen position"), static_cast<int>(vsim::GpsGlitchMode::Freeze));
  glitchN_ = spin(-100000.0, 100000.0, 1, 1.0, 0.0, QStringLiteral(" m"));
  glitchE_ = spin(-100000.0, 100000.0, 1, 1.0, 0.0, QStringLiteral(" m"));
  glitchD_ = spin(-100000.0, 100000.0, 1, 1.0, 0.0, QStringLiteral(" m"));
  glitchDur_ = spin(0.0, 3600.0, 1, 1.0, 10.0, QStringLiteral(" s"));
  glitchDur_->setSpecialValueText(tr("until cleared"));
  glitchMode_->setToolTip(
      tr("Position jump: the reported position moves by the offset and stays. "
         "Loss of fix: no reports. Frozen position: reports repeat the last "
         "good one."));
  glitchDur_->setToolTip(tr("Simulated seconds the fault lasts."));
  fault->addRow(tr("Fault:"), glitchMode_);
  fault->addRow(tr("Offset north:"), glitchN_);
  fault->addRow(tr("Offset east:"), glitchE_);
  fault->addRow(tr("Offset down:"), glitchD_);
  fault->addRow(tr("Duration:"), glitchDur_);
  col->addLayout(fault);
  {
    auto *row = new QHBoxLayout();
    row->addStretch();
    glitchClearBtn_ = new QPushButton(tr("End fault"), body);
    glitchSendBtn_ = new ui::SuccessButton(tr("Send fault"), body);
    glitchSendBtn_->setToolTip(tr("Start the fault now."));
    glitchClearBtn_->setToolTip(tr("End the receiver fault now."));
    row->addWidget(glitchClearBtn_);
    row->addWidget(glitchSendBtn_);
    col->addLayout(row);
    connect(glitchSendBtn_, &QPushButton::clicked, this,
            [this] { onSendGpsGlitch(false); });
    connect(glitchClearBtn_, &QPushButton::clicked, this,
            [this] { onSendGpsGlitch(true); });
  }
  // The offset only means something for a position jump.
  auto offsetsOnlyForJump = [this] {
    const bool jump = glitchMode_->currentData().toInt() ==
                      static_cast<int>(vsim::GpsGlitchMode::Offset);
    for (QDoubleSpinBox *s : {glitchN_, glitchE_, glitchD_})
      s->setEnabled(jump);
  };
  connect(glitchMode_, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
          [offsetsOnlyForJump](int) { offsetsOnlyForJump(); });
  offsetsOnlyForJump();

  engineIgnored_ = new QLabel(body);
  engineIgnored_->setWordWrap(true);
  engineIgnored_->setStyleSheet(
      QString("color:%1; font-size:11px;").arg(Theme::hex(Theme::kTextMuted)));
  engineIgnored_->hide();
  col->addWidget(engineIgnored_);

  sec->setContentWidget(body);
  root->addWidget(sec);
}

void WorldEditorWidget::syncGpsToUi() {
  gpsSyncing_ = true;
  if (gpsEnable_)
    gpsEnable_->setChecked(gps_.enabled);
  if (gpsRate_)
    gpsRate_->setValue(gps_.rateHz);
  if (gpsPosNoise_)
    gpsPosNoise_->setValue(gps_.posNoiseM);
  if (gpsVelNoise_)
    gpsVelNoise_->setValue(gps_.velNoiseMps);
  if (gpsLag_)
    gpsLag_->setValue(gps_.lagMs);
  if (gpsSats_)
    gpsSats_->setValue(gps_.sats);
  gpsSyncing_ = false;
  if (gpsApplyBtn_)
    gpsApplyBtn_->setEnabled(false); // freshly synced = clean
}

void WorldEditorWidget::syncUiToGps() {
  gps_.enabled = gpsEnable_->isChecked();
  gps_.rateHz = static_cast<float>(gpsRate_->value());
  gps_.posNoiseM = static_cast<float>(gpsPosNoise_->value());
  gps_.velNoiseMps = static_cast<float>(gpsVelNoise_->value());
  gps_.lagMs = static_cast<float>(gpsLag_->value());
  gps_.sats = static_cast<int>(gpsSats_->value());
}

void WorldEditorWidget::syncUiToGlitch() {
  glitch_.mode = static_cast<vsim::GpsGlitchMode>(glitchMode_->currentData().toInt());
  glitch_.offsetN = static_cast<float>(glitchN_->value());
  glitch_.offsetE = static_cast<float>(glitchE_->value());
  glitch_.offsetD = static_cast<float>(glitchD_->value());
  glitch_.durationS = static_cast<float>(glitchDur_->value());
}

void WorldEditorWidget::onApplyGps() {
  syncUiToGps();
  if (gpsApplyBtn_)
    gpsApplyBtn_->setEnabled(false); // clean until next edit
  emit gpsApplied();
}

void WorldEditorWidget::onSendGpsGlitch(bool clear) {
  if (clear) {
    glitch_ = vsim::GpsGlitchConfig{}; // mode None ends the fault
  } else {
    syncUiToGlitch();
  }
  emit gpsGlitchRequested();
}

void WorldEditorWidget::setGpsConfig(const vsim::GpsConfig &g) {
  gps_ = g;
  syncGpsToUi();
}

void WorldEditorWidget::setGpsGlitchConfig(const vsim::GpsGlitchConfig &f) {
  glitch_ = f;
  if (!glitchMode_)
    return;
  // None is not a form choice (End fault is its button): show a jump.
  const int idx = glitchMode_->findData(static_cast<int>(f.mode));
  glitchMode_->setCurrentIndex(idx >= 0 ? idx : 0);
  glitchN_->setValue(f.offsetN);
  glitchE_->setValue(f.offsetE);
  glitchD_->setValue(f.offsetD);
  glitchDur_->setValue(f.durationS);
}

void WorldEditorWidget::setEngineIgnoredCount(uint32_t n) {
  if (!engineIgnored_ || n == ignoredShown_)
    return;
  ignoredShown_ = n;
  if (n == 0) {
    engineIgnored_->hide();
    return;
  }
  engineIgnored_->setText(
      tr("The engine ignored %n control message(s) it does not recognise. "
         "Its module may be older than the SDK this build expects.",
         nullptr, static_cast<int>(n)));
  engineIgnored_->show();
}

QString WorldEditorWidget::serializeProcedural(const vsim::WorldConfig &w) {
  const QJsonObject p = worldToJson(w).value("procedural").toObject();
  if (p.isEmpty())
    return QString();
  return QString::fromUtf8(QJsonDocument(p).toJson(QJsonDocument::Compact));
}

bool WorldEditorWidget::deserializeProcedural(vsim::WorldConfig &w,
                                              const QString &json) {
  QJsonParseError err;
  const QJsonDocument d = QJsonDocument::fromJson(json.toUtf8(), &err);
  if (err.error != QJsonParseError::NoError || !d.isObject())
    return false;
  const vsim::WorldConfig t =
      worldFromJson(QJsonObject{{"procedural", d.object()}});
  w.proceduralBiome = t.proceduralBiome;
  w.proceduralSeed = t.proceduralSeed;
  w.proceduralSizeM = t.proceduralSizeM;
  w.proceduralResolution = t.proceduralResolution;
  w.worldPreset = t.worldPreset;
  w.field = t.field;
  w.flora = t.flora;
  w.look = t.look;
  return true;
}

void WorldEditorWidget::syncWindToUi() {
  windSyncing_ = true;
  if (windN_)
    windN_->setValue(wind_.steady.x());
  if (windE_)
    windE_->setValue(wind_.steady.y());
  if (windD_)
    windD_->setValue(wind_.steady.z());
  if (gustAmp_)
    gustAmp_->setValue(wind_.gustAmp);
  if (gustPeriod_)
    gustPeriod_->setValue(wind_.gustPeriod);
  if (turbSigma_)
    turbSigma_->setValue(wind_.turbSigma);
  if (windEnable_)
    windEnable_->setChecked(wind_.enabled);
  windSyncing_ = false;
  if (windApplyBtn_)
    windApplyBtn_->setEnabled(false); // freshly synced = clean
}

void WorldEditorWidget::syncUiToWind() {
  wind_.steady = QVector3D(static_cast<float>(windN_->value()),
                           static_cast<float>(windE_->value()),
                           static_cast<float>(windD_->value()));
  wind_.gustAmp = static_cast<float>(gustAmp_->value());
  wind_.gustPeriod = static_cast<float>(gustPeriod_->value());
  wind_.turbSigma = static_cast<float>(turbSigma_->value());
  wind_.enabled = windEnable_->isChecked();
}

void WorldEditorWidget::onApplyWind() {
  syncUiToWind();
  if (windApplyBtn_)
    windApplyBtn_->setEnabled(false); // clean until next edit
  emit windApplied();
}

void WorldEditorWidget::setWindConfig(const vsim::WindConfig &w) {
  wind_ = w;
  syncWindToUi();
}

void WorldEditorWidget::setWindReadout(float speedMs, float dirDeg) {
  if (!windReadout_)
    return;
  windReadout_->setText(
      tr("wind: %1 m/s @ %2°").arg(speedMs, 0, 'f', 1).arg(dirDeg, 0, 'f', 0));
}

void WorldEditorWidget::buildLooksSection(QVBoxLayout *root) {
  auto *sec = new CollapsibleSection(tr("Looks"), this, /*expanded=*/false);
  auto *body = new QWidget();
  auto *col = new QVBoxLayout(body);

  auto *hint = new QLabel(
      tr("How the ground is drawn. Nothing here changes the physics."), body);
  hint->setWordWrap(true);
  hint->setStyleSheet(
      QString("color:%1; font-size:11px;").arg(Theme::hex(Theme::kTextMuted)));
  col->addWidget(hint);

  auto group = [&](const QString &title) {
    auto *l = new QLabel(title, body);
    l->setStyleSheet(QString("color:%1; font-weight:bold; font-size:11px;")
                         .arg(Theme::hex(Theme::kTextMuted)));
    col->addWidget(l);
  };

  group(tr("Surface colour: elevation fraction (0=valley, 1=peak)"));
  {
    auto *f = new QFormLayout();
    addKnob(f, tr("Brown above:"), 0, 2, 2, 0.02, &cfg_.field.colBrownT, {});
    addKnob(f, tr("Rock above:"), 0, 2, 2, 0.02, &cfg_.field.colRockT, {});
    addKnob(f, tr("Snow above:"), 0, 2, 2, 0.02, &cfg_.field.colSnowT, {});
    addKnob(f, tr("Slope→rock:"), 0, 1, 2, 0.02, &cfg_.field.colSlopeT, {});
    col->addLayout(f);
  }
#ifdef VAYU_SIM_GRASS
  group(tr("Grass: flatness 1=flat, 0=vertical"));
  {
    auto *f = new QFormLayout();
    addKnob(f, tr("Spacing (density):"), 0.15, 4.0, 2, 0.05, &cfg_.flora.spacing,
            tr(" m"));
    addKnob(f, tr("Blades per cell:"), 1, 12, 0, 1, &cfg_.flora.bladesPerCell,
            {});
    addKnob(f, tr("Height limit:"), 0, 1, 2, 0.02, &cfg_.flora.grassMaxFrac, {});
    addKnob(f, tr("Slope start:"), 0, 1, 2, 0.02, &cfg_.flora.slopeLo, {});
    addKnob(f, tr("Slope full:"), 0, 1, 2, 0.02, &cfg_.flora.slopeHi, {});
    addKnob(f, tr("Flower fraction:"), 0, 0.4, 2, 0.01, &cfg_.flora.flowerFrac,
            {});
    addKnob(f, tr("Blade height mean:"), 0.05, 1.5, 2, 0.02,
            &cfg_.flora.heightMean, tr(" m"));
    addKnob(f, tr("Blade height σ:"), 0.0, 0.5, 2, 0.01,
            &cfg_.flora.heightStdDev, tr(" m"));
    col->addLayout(f);
  }
  group(tr("Grass shading & lighting"));
  {
    auto *f = new QFormLayout();
    addKnob(f, tr("Sun intensity:"), 0, 3, 2, 0.05, &cfg_.look.sunIntensity, {});
    addKnob(f, tr("Ambient strength:"), 0, 3, 2, 0.05,
            &cfg_.look.ambientStrength, {});
    addKnob(f, tr("Grass brightness:"), 0, 3, 2, 0.05, &cfg_.look.brightness,
            {});
    addKnob(f, tr("Tip warmth:"), 0, 2, 2, 0.05, &cfg_.look.tipWarmth, {});
    addKnob(f, tr("Backlight (SSS):"), 0, 3, 2, 0.05, &cfg_.look.backlight, {});
    addKnob(f, tr("Sheen:"), 0, 3, 2, 0.05, &cfg_.look.sheen, {});
    addKnob(f, tr("Vein strength:"), 0, 3, 2, 0.05, &cfg_.look.veinStrength, {});
    addKnob(f, tr("Root darkness:"), 0, 0.6, 2, 0.02, &cfg_.look.rootDarkness,
            {});
    addKnob(f, tr("Face-camera fraction:"), 0, 1, 2, 0.05,
            &cfg_.look.faceCameraFrac, {});
    col->addLayout(f);
  }
#endif // VAYU_SIM_GRASS

  sec->setContentWidget(body);
  root->addWidget(sec);
}

void WorldEditorWidget::buildWorldMeshSection(QVBoxLayout *root) {
  auto *sec =
      new CollapsibleSection(tr("World source"), this, /*expanded=*/false);
  auto *body = new QWidget();
  auto *col = new QVBoxLayout(body);

  // Generated (a procedural world, streamed endlessly) or a mesh file: an
  // explicit choice, where the old Biome "None" meant a mesh by accident.
  procBiome_ = new QComboBox(body);
  procBiome_->addItem(tr("Generated world"), QStringLiteral("endless"));
  procBiome_->addItem(tr("Use a mesh file…"), QString());
  procBiome_->setToolTip(
      tr("Generated: the Terrain settings above build the world. Mesh file: "
         "fly in a world you import (.glb/.gltf/.obj/.stl/.blend); the terrain "
         "settings do not apply."));
  {
    auto *f = new QFormLayout();
    f->addRow(tr("World source:"), procBiome_);
    col->addLayout(f);
  }
  connect(procBiome_, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
          [this](int) {
            if (procSyncing_)
              return;
            if (pending_)
              flushPendingApply();
            const QString want = procBiome_->currentData().toString();
            if (want.isEmpty()) {
              recordUndo();
              cfg_.proceduralBiome.clear();
            } else if (!vsim::isStreamedBiome(cfg_.proceduralBiome)) {
              recordUndo();
              cfg_.proceduralBiome = want; // back to a generated world
            } else {
              return; // already generated (a preset's own biome stays)
            }
            markApplied();
            emit worldMeshChanged();
          });

  worldMeshLabel_ = new QLabel(tr("(none)"), body);
  worldMeshLabel_->setWordWrap(true);
  worldMeshLabel_->setStyleSheet(
      QString("color:%1; font-size:11px;").arg(Theme::hex(Theme::kTextMuted)));
  col->addWidget(worldMeshLabel_);

  {
    auto *row = new QHBoxLayout();
    auto *imp = new ui::GhostButton(tr("Import…"), body);
    ui::setButtonIcon(imp, ui::Icon::Import);
    imp->setToolTip(tr("Import a world mesh (.glb/.gltf/.obj/.stl/.blend). "
                       "Rendered now; collision is a later phase."));
    auto *clr = new ui::DangerButton(tr("Clear"), body);
    ui::setButtonIcon(clr, ui::Icon::Clear);
    connect(imp, &QPushButton::clicked, this,
            &WorldEditorWidget::onImportWorldMesh);
    connect(clr, &QPushButton::clicked, this,
            &WorldEditorWidget::onClearWorldMesh);
    row->addWidget(imp);
    row->addWidget(clr);
    row->addStretch();
    col->addLayout(row);
  }
  {
    auto *form = new QFormLayout();
    worldScale_ = spin(0.0001, 10000.0, 4, 0.1, cfg_.worldScale);
    worldScale_->setToolTip(tr("Mesh units → metres."));
    worldUpAxis_ = new QComboBox(body);
    worldUpAxis_->addItem(tr("Z-up (Blender)"), 0);
    worldUpAxis_->addItem(tr("Y-up (glTF)"), 1);
    worldUpAxis_->setCurrentIndex(cfg_.worldUpAxis == 1 ? 1 : 0);
    auto onEdit = [this] {
      if (worldMeshSyncing_)
        return;
      cfg_.worldScale = static_cast<float>(worldScale_->value());
      cfg_.worldUpAxis = worldUpAxis_->currentData().toInt();
      cfg_.worldMeshOffset =
          QVector3D(worldOffset_[0]->value(), worldOffset_[1]->value(),
                    worldOffset_[2]->value());
      if (!cfg_.worldMeshPath.isEmpty())
        emit worldMeshChanged();
    };
    connect(worldScale_, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
            this, [onEdit] { onEdit(); });
    connect(worldUpAxis_, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, [onEdit] { onEdit(); });
    form->addRow(tr("Scale:"), worldScale_);
    form->addRow(tr("Up axis:"), worldUpAxis_);

    // World placement (NED metres): move the imported world so the drone's
    // spawn (the origin) isn't trapped inside/under it. X=north, Y=east,
    // Z=down — so a negative Z lifts the world above the spawn.
    auto *offRow = new QHBoxLayout();
    const char *lbl[3] = {"N", "E", "D"};
    for (int i = 0; i < 3; ++i) {
      worldOffset_[i] = spin(-10000.0, 10000.0, 2, 0.5, cfg_.worldMeshOffset[i],
                             QStringLiteral(" m"));
      worldOffset_[i]->setToolTip(tr("World placement offset (NED): N(orth)/"
                                     "E(ast)/D(own). Negative D lifts it up."));
      offRow->addWidget(new QLabel(tr(lbl[i]), body));
      offRow->addWidget(worldOffset_[i]);
      connect(worldOffset_[i],
              QOverload<double>::of(&QDoubleSpinBox::valueChanged), this,
              [onEdit] { onEdit(); });
    }
    form->addRow(tr("Offset:"), offRow);
    col->addLayout(form);
  }

  sec->setContentWidget(body);
  root->addWidget(sec);
}

void WorldEditorWidget::onImportWorldMesh() {
  const QString path = QFileDialog::getOpenFileName(
      this, tr("Import world mesh"), QString(),
      tr("Meshes (*.glb *.gltf *.obj *.stl *.ply *.blend);;All files (*)"));
  if (path.isEmpty())
    return;
  cfg_.worldMeshPath = path;
  if (worldMeshLabel_)
    worldMeshLabel_->setText(QFileInfo(path).fileName());
  emit worldMeshChanged();
}

void WorldEditorWidget::onClearWorldMesh() {
  cfg_.worldMeshPath.clear();
  if (worldMeshLabel_)
    worldMeshLabel_->setText(tr("(none)"));
  emit worldMeshChanged();
}

void WorldEditorWidget::onSaveWorld() {
  syncUiToConfig();
  QString path = QFileDialog::getSaveFileName(this, tr("Save world"), QString(),
                                              tr("Vayu world (*.vworld)"));
  if (path.isEmpty())
    return;
  if (!path.endsWith(".vworld", Qt::CaseInsensitive))
    path += ".vworld";
  QFile f(path);
  if (!f.open(QIODevice::WriteOnly | QIODevice::Truncate)) {
    if (fileStatus_)
      fileStatus_->setText(tr("Save failed: %1").arg(f.errorString()));
    return;
  }
  f.write(QJsonDocument(worldToJson(cfg_)).toJson(QJsonDocument::Indented));
  if (fileStatus_)
    fileStatus_->setText(tr("Saved %1 (%2 obstacles)")
                             .arg(QFileInfo(path).fileName())
                             .arg(cfg_.obstacles.size()));
}

void WorldEditorWidget::onLoadWorld() {
  const QString path =
      QFileDialog::getOpenFileName(this, tr("Load world"), QString(),
                                   tr("Vayu world (*.vworld);;All files (*)"));
  if (path.isEmpty())
    return;
  QFile f(path);
  if (!f.open(QIODevice::ReadOnly)) {
    if (fileStatus_)
      fileStatus_->setText(tr("Load failed: %1").arg(f.errorString()));
    return;
  }
  QJsonParseError pe;
  const QJsonDocument doc = QJsonDocument::fromJson(f.readAll(), &pe);
  if (pe.error != QJsonParseError::NoError || !doc.isObject()) {
    if (fileStatus_)
      fileStatus_->setText(tr("Load failed: invalid world JSON"));
    return;
  }
  loadWorldObject(doc.object());
  if (fileStatus_)
    fileStatus_->setText(tr("Loaded %1 (%2 obstacles)")
                             .arg(QFileInfo(path).fileName())
                             .arg(cfg_.obstacles.size()));
}

void WorldEditorWidget::loadWorldObject(const QJsonObject &o) {
  setConfig(worldFromJson(o));
  // Push to the daemon (env) + renderer/persistence (obstacles) + reload the
  // imported world mesh (a .vworld can carry world_mesh_path/scale/up-axis, so
  // without this the mesh fields update but the geometry never (re)loads).
  emit worldApplied();
  emit obstaclesChanged();
  emit worldMeshChanged();
}

QString WorldEditorWidget::userPresetName() const {
  const QString d = procPreset_ ? procPreset_->currentData().toString() : QString();
  return d.startsWith(kUserPrefix) ? d.mid(kUserPrefix.size()) : QString();
}

void WorldEditorWidget::updatePresetButtons() {
  if (delPresetBtn_)
    delPresetBtn_->setEnabled(!userPresetName().isEmpty());
}

void WorldEditorWidget::refreshUserPresets(const QString &select) {
  QSignalBlocker b(procPreset_);
  while (procPreset_->count() > builtinPresetCount_)
    procPreset_->removeItem(procPreset_->count() - 1);
  const QStringList names =
      userPresetStore().list(vsim::UserPresetStore::Kind::World);
  if (!names.isEmpty())
    procPreset_->insertSeparator(procPreset_->count());
  for (const QString &n : names)
    procPreset_->addItem(n, kUserPrefix + n);
  const int i =
      select.isEmpty() ? -1 : procPreset_->findData(kUserPrefix + select);
  procPreset_->setCurrentIndex(i < 0 ? 0 : i);
  updatePresetButtons();
}

vsim::UserPresetStore::SaveResult
WorldEditorWidget::saveUserPreset(const QString &name, bool overwrite) {
  syncUiToConfig();
  vsim::UserPresetStore st = userPresetStore();
  QString saved;
  const auto r = st.save(vsim::UserPresetStore::Kind::World, name,
                         worldToJson(cfg_), overwrite, &saved);
  if (r != vsim::UserPresetStore::SaveResult::Ok)
    return r;
  refreshUserPresets(saved);
  if (fileStatus_)
    fileStatus_->setText(tr("Saved preset \"%1\" (%2 obstacles)")
                             .arg(saved)
                             .arg(cfg_.obstacles.size()));
  return r;
}

bool WorldEditorWidget::deleteUserPreset(const QString &name) {
  vsim::UserPresetStore st = userPresetStore();
  if (!st.remove(vsim::UserPresetStore::Kind::World, name))
    return false;
  const bool wasShown = userPresetName().compare(name, Qt::CaseInsensitive) == 0;
  refreshUserPresets(wasShown ? QString() : userPresetName());
  if (fileStatus_)
    fileStatus_->setText(tr("Deleted preset \"%1\".").arg(name));
  return true;
}

void WorldEditorWidget::onSavePreset() {
  bool ok = false;
  const QString name = QInputDialog::getText(
      this, tr("Save as preset"),
      tr("Preset name (max %1 characters):")
          .arg(vsim::UserPresetStore::kMaxNameLength),
      QLineEdit::Normal, userPresetName(), &ok);
  if (!ok)
    return;
  auto r = saveUserPreset(name, false);
  if (r == vsim::UserPresetStore::SaveResult::Exists &&
      QMessageBox::question(this, tr("Replace preset"),
                            tr("A preset named \"%1\" exists. Replace it?")
                                .arg(name.trimmed())) == QMessageBox::Yes)
    r = saveUserPreset(name, true);
  if (r != vsim::UserPresetStore::SaveResult::Ok && fileStatus_)
    fileStatus_->setText(tr("Preset not saved: %1")
                             .arg(vsim::UserPresetStore::saveResultText(r)));
}

void WorldEditorWidget::onDeletePreset() {
  const QString name = userPresetName();
  if (name.isEmpty())
    return;
  if (QMessageBox::question(this, tr("Delete preset"),
                            tr("Delete the preset \"%1\"?").arg(name)) !=
      QMessageBox::Yes)
    return;
  if (!deleteUserPreset(name) && fileStatus_)
    fileStatus_->setText(tr("Could not delete preset \"%1\".").arg(name));
}

void WorldEditorWidget::buildObstacleSection(QVBoxLayout *root) {
  auto *sec = new CollapsibleSection(tr("Objects"), this, /*expanded=*/false);
  auto *body = new QWidget();
  auto *col = new QVBoxLayout(body);

  auto *hint = new QLabel(
      tr("Click a shape in the 3D view to select; G move · R rotate · S scale, "
         "X/Y/Z to constrain, click to confirm / Esc to cancel."));
  hint->setWordWrap(true);
  hint->setStyleSheet(
      QString("color:%1; font-size:11px;").arg(Theme::hex(Theme::kTextDim)));
  col->addWidget(hint);

  obsList_ = new QListWidget();
  obsList_->setMaximumHeight(120);
  obsList_->setToolTip(tr("Static world shapes. Drone flies through them for "
                          "now (collision is a later phase)."));
  connect(obsList_, &QListWidget::currentRowChanged, this,
          &WorldEditorWidget::onObstacleSelected);
  col->addWidget(obsList_);

  {
    auto *btns = new QHBoxLayout();
    auto *addBox = new ui::GhostButton(tr("Box"));
    ui::setButtonIcon(addBox, ui::Icon::Plus);
    auto *addSph = new ui::GhostButton(tr("Sphere"));
    ui::setButtonIcon(addSph, ui::Icon::Plus);
    auto *addCyl = new ui::GhostButton(tr("Cyl"));
    ui::setButtonIcon(addCyl, ui::Icon::Plus);
    auto *del = new ui::DangerButton(tr("Remove"));
    ui::setButtonIcon(del, ui::Icon::Trash);
    connect(addBox, &QPushButton::clicked, this,
            [this] { onAddObstacle(vsim::Obstacle::Box); });
    connect(addSph, &QPushButton::clicked, this,
            [this] { onAddObstacle(vsim::Obstacle::Sphere); });
    connect(addCyl, &QPushButton::clicked, this,
            [this] { onAddObstacle(vsim::Obstacle::Cylinder); });
    connect(del, &QPushButton::clicked, this,
            &WorldEditorWidget::onRemoveObstacle);
    btns->addWidget(addBox);
    btns->addWidget(addSph);
    btns->addWidget(addCyl);
    btns->addStretch();
    btns->addWidget(del);
    col->addLayout(btns);
  }

  // Per-obstacle edit grid. size: box=full extents (X,Y,Z); sphere=radius is
  // X; cylinder=radius X, height Z. pos/rot in the NED world frame.
  auto *grid = new QGridLayout();
  grid->setHorizontalSpacing(4);
  grid->setVerticalSpacing(2);
  auto field = [&](int row, const QString &label, QDoubleSpinBox **out, int n) {
    grid->addWidget(new QLabel(label), row, 0);
    for (int i = 0; i < n; ++i) {
      out[i] = spin(-100.0, 100.0, 3, 0.1, 0.0);
      connect(out[i], QOverload<double>::of(&QDoubleSpinBox::valueChanged),
              this, [this] { onObstacleFieldChanged(); });
      grid->addWidget(out[i], row, 1 + i);
    }
  };
  field(0, tr("Pos (m):"), obsPos_, 3);
  field(1, tr("Size (m):"), obsSize_, 3);
  for (auto *s : obsSize_)
    s->setRange(0.05, 100.0);
  field(2, tr("Rot (°):"), obsRot_, 3);
  for (auto *s : obsRot_)
    s->setRange(-180.0, 180.0);
  grid->addWidget(new QLabel(tr("Restit.:")), 3, 0);
  obsRest_ = spin(0.0, 1.0, 2, 0.05, 0.3);
  connect(obsRest_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this,
          [this] { onObstacleFieldChanged(); });
  grid->addWidget(obsRest_, 3, 1);
  col->addLayout(grid);

  sec->setContentWidget(body);
  root->addWidget(sec);

  refreshObstacleList();
  syncFormFromSelection();
}

void WorldEditorWidget::onAddObstacle(int type) {
  vsim::Obstacle o;
  o.type = type;
  if (type == vsim::Obstacle::Sphere)
    o.size = {0.5f, 0.5f, 0.5f};
  if (type == vsim::Obstacle::Cylinder)
    o.size = {0.4f, 0.4f, 1.0f};
  cfg_.obstacles.push_back(o);
  noteObstacleEdit();
  refreshObstacleList();
  if (obsList_)
    obsList_->setCurrentRow(cfg_.obstacles.size() - 1);
  emit obstaclesChanged();
}

void WorldEditorWidget::onRemoveObstacle() {
  const int r = obsList_ ? obsList_->currentRow() : -1;
  if (r < 0 || r >= cfg_.obstacles.size())
    return;
  cfg_.obstacles.remove(r);
  noteObstacleEdit();
  refreshObstacleList();
  emit obstaclesChanged();
}

void WorldEditorWidget::onObstacleSelected(int row) {
  syncFormFromSelection();
  emit obstacleSelectionChanged(row);
}

void WorldEditorWidget::setObstacleFromGizmo(int index, QVector3D pos,
                                             QVector3D size, QVector3D rotate) {
  if (index < 0 || index >= cfg_.obstacles.size())
    return;
  vsim::Obstacle &o = cfg_.obstacles[index];
  o.pos = pos;
  o.size = size;
  o.rotate = rotate;
  noteObstacleEdit();
  if (obsList_ && obsList_->currentRow() != index)
    obsList_->setCurrentRow(index);
  syncFormFromSelection();
  refreshObstacleList();
  emit obstaclesChanged();
}

void WorldEditorWidget::selectObstacleRow(int index) {
  if (!obsList_)
    return;
  if (index >= 0 && index < cfg_.obstacles.size()) {
    if (obsList_->currentRow() != index)
      obsList_->setCurrentRow(index);
  } else {
    obsList_->setCurrentRow(-1);
  }
}

void WorldEditorWidget::onObstacleFieldChanged() {
  if (obsSyncing_)
    return;
  const int r = obsList_ ? obsList_->currentRow() : -1;
  if (r < 0 || r >= cfg_.obstacles.size())
    return;
  vsim::Obstacle &o = cfg_.obstacles[r];
  o.pos =
      QVector3D(obsPos_[0]->value(), obsPos_[1]->value(), obsPos_[2]->value());
  o.size = QVector3D(obsSize_[0]->value(), obsSize_[1]->value(),
                     obsSize_[2]->value());
  o.rotate =
      QVector3D(obsRot_[0]->value(), obsRot_[1]->value(), obsRot_[2]->value());
  o.restitution = static_cast<float>(obsRest_->value());
  noteObstacleEdit();
  refreshObstacleList();
  if (obsList_)
    obsList_->setCurrentRow(r); // refresh keeps selection
  emit obstaclesChanged();
}

void WorldEditorWidget::refreshObstacleList() {
  if (!obsList_)
    return;
  const int keep = obsList_->currentRow();
  QSignalBlocker b(obsList_);
  obsList_->clear();
  static const char *kName[] = {"Box", "Sphere", "Cylinder"};
  for (const vsim::Obstacle &o : cfg_.obstacles) {
    const int t = (o.type >= 0 && o.type <= 2) ? o.type : 0;
    obsList_->addItem(QString("%1  (%2, %3, %4)")
                          .arg(kName[t])
                          .arg(o.pos.x(), 0, 'f', 1)
                          .arg(o.pos.y(), 0, 'f', 1)
                          .arg(o.pos.z(), 0, 'f', 1));
  }
  if (keep >= 0 && keep < cfg_.obstacles.size())
    obsList_->setCurrentRow(keep);
}

void WorldEditorWidget::syncFormFromSelection() {
  const int r = obsList_ ? obsList_->currentRow() : -1;
  const bool ok = (r >= 0 && r < cfg_.obstacles.size());
  obsSyncing_ = true;
  if (ok) {
    const vsim::Obstacle &o = cfg_.obstacles[r];
    const QVector3D pv[3] = {o.pos, o.size, o.rotate};
    QDoubleSpinBox **grp[3] = {obsPos_, obsSize_, obsRot_};
    for (int g = 0; g < 3; ++g)
      for (int i = 0; i < 3; ++i)
        grp[g][i]->setValue(pv[g][i]);
    obsRest_->setValue(o.restitution);
  }
  for (int i = 0; i < 3; ++i) {
    obsPos_[i]->setEnabled(ok);
    obsSize_[i]->setEnabled(ok);
    obsRot_[i]->setEnabled(ok);
  }
  obsRest_->setEnabled(ok);
  obsSyncing_ = false;
}

void WorldEditorWidget::syncConfigToUi() {
  lastPreset_ = cfg_.worldPreset;
  lastPresetSeed_ = cfg_.proceduralSeed;
  gravity_->setValue(cfg_.gravity);
  groundZ_->setValue(cfg_.ground_z);
  rest_->setValue(cfg_.restitution);
  linDrag_->setValue(cfg_.linear_drag);
  angDrag_->setValue(cfg_.angular_drag);
  rightGain_->setValue(cfg_.ground_right_gain);
  rightDamp_->setValue(cfg_.ground_right_damp);
  syncProcToUi();
}

// Refresh every widget the procedural section's pull() reads (biome, preset,
// seed, size, resolution, knobs) from cfg_, silently (procSyncing_), so a
// later pull() cannot write stale values back over an applied preset.
void WorldEditorWidget::syncProcToUi() {
  procSyncing_ = true;
  if (procBiome_) {
    // Any procedural biome (a preset's, "endless", legacy "meadow") is a
    // generated world; only an empty biome is a mesh file.
    const bool generated = vsim::isStreamedBiome(cfg_.proceduralBiome);
    const int idx = procBiome_->findData(generated ? QStringLiteral("endless")
                                                   : QString());
    procBiome_->setCurrentIndex(idx >= 0 ? idx : 0);
  }
  if (procPreset_) {
    const int pi = procPreset_->findData(cfg_.worldPreset);
    procPreset_->setCurrentIndex(pi >= 0 ? pi : 0);
  }
  if (procSeed_)
    procSeed_->setValue(static_cast<int>(cfg_.proceduralSeed));
  for (auto &f : procKnobSyncers_)
    f(); // refresh the tuning knobs from cfg_
  updateKnobVisibility();
  procSyncing_ = false;
  refreshModifiedMark();
}

void WorldEditorWidget::syncUiToConfig() {
  cfg_.gravity = static_cast<float>(gravity_->value());
  cfg_.ground_z = static_cast<float>(groundZ_->value());
  cfg_.restitution = static_cast<float>(rest_->value());
  cfg_.linear_drag = static_cast<float>(linDrag_->value());
  cfg_.angular_drag = static_cast<float>(angDrag_->value());
  cfg_.ground_right_gain = static_cast<float>(rightGain_->value());
  cfg_.ground_right_damp = static_cast<float>(rightDamp_->value());
}

void WorldEditorWidget::onApply() {
  syncUiToConfig();
  emit worldApplied();
}

void WorldEditorWidget::setConfig(const vsim::WorldConfig &c) {
  cfg_ = c;
  pending_ = false;
  recomputeEditMarks();
  syncConfigToUi();
  markApplied();
  refreshObstacleList();
  syncFormFromSelection();
  worldMeshSyncing_ = true;
  if (worldMeshLabel_)
    worldMeshLabel_->setText(cfg_.worldMeshPath.isEmpty()
                                 ? tr("(none)")
                                 : QFileInfo(cfg_.worldMeshPath).fileName());
  if (worldScale_)
    worldScale_->setValue(cfg_.worldScale);
  if (worldUpAxis_)
    worldUpAxis_->setCurrentIndex(cfg_.worldUpAxis == 1 ? 1 : 0);
  for (int i = 0; i < 3; ++i)
    if (worldOffset_[i])
      worldOffset_[i]->setValue(cfg_.worldMeshOffset[i]);
  worldMeshSyncing_ = false;
}

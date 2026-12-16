cmake_minimum_required(VERSION 3.20)
project(Navigator VERSION 0.9.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# NavLink v2 generated codec compiles as C (extern "C" header), so enable the C
# language for this Qt project (navlink/INTEGRATION.md, Phase 0).
enable_language(C)

#-------------------------
# NavLink v2 generated codec (single source of truth: navlink/dialect.json)
#-------------------------
# Generate the C codec at configure time into the build tree and compile it into
# Navigator (the same .c the firmware builds; the header is extern "C"). Nothing
# generated is committed; regenerated every configure so it can never drift.
set(NAVLINK_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../navlink)
set(NAVLINK_GEN ${CMAKE_CURRENT_BINARY_DIR}/navlink_gen)
# The library release (navlink/nav.toml), shown in the status bar. NAVLINK_VERSION
# in the codec is the wire protocol byte (2), not a release.
file(STRINGS ${NAVLINK_DIR}/nav.toml NAVLINK_VERSION_LINE
     REGEX "^version[ ]*=[ ]*\"[0-9]+\\.[0-9]+\\.[0-9]+\"")
if(NAVLINK_VERSION_LINE MATCHES "\"([0-9]+\\.[0-9]+\\.[0-9]+)\"")
  set(NAVLINK_RELEASE ${CMAKE_MATCH_1})
else()
  message(FATAL_ERROR "no version in ${NAVLINK_DIR}/nav.toml")
endif()
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
             ${NAVLINK_DIR}/nav.toml)
add_compile_definitions(NAVIGATOR_NAVLINK_RELEASE="${NAVLINK_RELEASE}")
execute_process(COMMAND ${CMAKE_COMMAND} -E make_directory ${NAVLINK_GEN})
execute_process(
  COMMAND python3 ${NAVLINK_DIR}/generate.py --lang c --out ${NAVLINK_GEN}
  RESULT_VARIABLE NAVLINK_GEN_RC)
if(NOT NAVLINK_GEN_RC EQUAL 0)
  message(FATAL_ERROR "navlink codegen failed (rc=${NAVLINK_GEN_RC})")
endif()
# One shared static lib so Navigator and the host SITL core (which compiles the
# firmware comm sources, incl. the v2-emitting telemetry_task.c) each link the
# codec exactly once. Defined before the SITL block below so that
# subdir can link it too.
add_library(navlink_codec STATIC ${NAVLINK_GEN}/c/navlink_msgs.c)
target_include_directories(navlink_codec SYSTEM PUBLIC ${NAVLINK_GEN}/c)

# The secured-frame layer of the pinned navlink (spec section 11): vendored
# Monocypher plus navlink_sec/navlink_sess. Only SecureLink.cpp includes it.
add_library(navlink_sec STATIC
    ${NAVLINK_DIR}/sec/navlink_sec.c
    ${NAVLINK_DIR}/sec/navlink_sess.c
    ${NAVLINK_DIR}/vendor/monocypher/monocypher.c)
target_include_directories(navlink_sec SYSTEM PUBLIC
    ${NAVLINK_DIR}/sec ${NAVLINK_DIR}/vendor/monocypher)
set_target_properties(navlink_sec PROPERTIES C_STANDARD 11 C_STANDARD_REQUIRED ON)
target_compile_definitions(navlink_sec PRIVATE BLAKE2_NO_UNROLLING)

set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTOUIC ON)
set(CMAKE_AUTORCC ON)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_COMPILE_COMMANDS_OUTPUT "${CMAKE_SOURCE_DIR}/compile_commands.json")

# -------------------------------------------------------
# In-app SITL simulator + autotune. These build the firmware host-sim
# (sim/host) and a pty/termios bridge to it, which need a POSIX host.
# Turn OFF to build a GCS-only binary on a non-POSIX host (e.g. Windows /
# MinGW / MSVC): Navigator then drops the simulator + autotune tabs but keeps
# all live-vehicle features (telemetry, calibration, commands, packet analyzer,
# replay). MainWindow already #ifdef's the SITL UI on NAVIGATOR_HAS_SITL.
# -------------------------------------------------------
option(NAVIGATOR_SITL "Build in-app SITL simulator + autotune (needs a POSIX host)" ON)

# The procedural grass/flora renderer (GpuGrass compute path + CPU flora scatter)
# is OFF by default: GpuGrass.cpp + procgen/Flora.cpp are not compiled and the
# renderer/UI grass code is #ifdef'd out (VAYU_SIM_GRASS). The source stays
# in-tree; turn it back on with -DNAVIGATOR_SIM_GRASS=ON.
option(NAVIGATOR_SIM_GRASS "Build the SITL renderer grass/flora" OFF)

# Qt's FindWrapOpenGL adds "-framework AGL" when it cannot find AGL, and AGL is
# gone from current macOS SDKs, so every target that links Qt6::OpenGL then
# fails to link. OpenGL.framework is linked anyway, so hand the wrapper that
# instead. Skipped when the cache variable is already set.
if(APPLE AND NOT WrapOpenGL_AGL)
    set(_nav_sdk "${CMAKE_OSX_SYSROOT}")
    if(NOT _nav_sdk)
        execute_process(COMMAND xcrun --show-sdk-path
                        OUTPUT_VARIABLE _nav_sdk
                        OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
    endif()
    if(_nav_sdk AND NOT EXISTS "${_nav_sdk}/System/Library/Frameworks/AGL.framework")
        set(WrapOpenGL_AGL
            "${_nav_sdk}/System/Library/Frameworks/OpenGL.framework"
            CACHE FILEPATH "AGL stand-in on SDKs without AGL")
    endif()
endif()

# Qt6 required modules
find_package(Qt6 REQUIRED COMPONENTS
    Core
    Widgets
    SerialPort
    Network
    OpenGL
    OpenGLWidgets
    Concurrent
)
find_package(ZLIB REQUIRED)  # PMTiles directories are gzip

# -------------------------------------------------------
# OS keychain for the link keys (QtKeychain, pinned source, static).
# Linux uses libsecret (GNOME Keyring, KeePassXC, ...) and KWallet over QtDBus;
# macOS the Keychain; Windows the Credential Manager. Without it the keys stay
# in the protected key file, and the Settings pane says so. A machine without
# libsecret-1-dev builds that way with a warning; the release jobs check that
# NAVIGATOR_HAS_KEYCHAIN is on so a release never silently loses the keychain.
# Offline: -DFETCHCONTENT_SOURCE_DIR_QTKEYCHAIN=<unpacked 0.18.0 source>.
# -------------------------------------------------------
option(NAVIGATOR_KEYCHAIN "Store link keys in the OS keychain (QtKeychain, pinned)" ON)
set(NAVIGATOR_HAS_KEYCHAIN FALSE)
if(NAVIGATOR_KEYCHAIN)
    set(_nk_ok TRUE)
    if(UNIX AND NOT APPLE)
        find_package(PkgConfig QUIET)
        if(PkgConfig_FOUND)
            pkg_check_modules(LIBSECRET libsecret-1>=0.18.0)
        endif()
        if(NOT LIBSECRET_FOUND)
            message(WARNING "libsecret-1 (libsecret-1-dev) not found: the OS "
                            "keychain is OFF, link keys stay in the key file.")
            set(_nk_ok FALSE)
        else()
            find_package(Qt6 REQUIRED COMPONENTS DBus)
        endif()
    endif()
    if(_nk_ok)
        include(FetchContent)
        # QtKeychain 0.18.0 (tag 0.18.0 = commit e86bc3cbb50b172be61ed857803a372412b6ad85),
        # BSD-3-Clause. The source tarball is checked against its SHA-256; the
        # sources are used unmodified.
        FetchContent_Declare(qtkeychain
            URL https://github.com/frankosterfeld/qtkeychain/archive/refs/tags/0.18.0.tar.gz
            URL_HASH SHA256=837af59f2b950760a73eff81ccae817f7d3051183b447438dc610bb984a41691)
        set(_nk_saved_shared ${BUILD_SHARED_LIBS})
        set(BUILD_SHARED_LIBS OFF)
        # Its own autotest (target and ctest entry 'basic') talks to the real
        # keychain; it is not ours to run, and it fails on a machine with none.
        set(BUILD_TESTING OFF CACHE BOOL "" FORCE)
        set(BUILD_TRANSLATIONS OFF CACHE BOOL "" FORCE)
        set(BUILD_TEST_APPLICATION OFF CACHE BOOL "" FORCE)
        set(BUILD_WITH_QT6 ON CACHE BOOL "" FORCE)
        set(BUILD_WITH_QT5 OFF CACHE BOOL "" FORCE)
        FetchContent_MakeAvailable(qtkeychain)
        set(BUILD_SHARED_LIBS ${_nk_saved_shared})
        if(TARGET qt6keychain)
            set(NAVIGATOR_HAS_KEYCHAIN TRUE)
            # The sources and the generated export header are not on the
            # target's interface when built in tree.
            set(NAVIGATOR_KEYCHAIN_INCLUDES
                ${qtkeychain_SOURCE_DIR} ${qtkeychain_BINARY_DIR})
        endif()
    endif()
endif()
# CI and the release jobs turn this on: a build that was meant to carry the
# keychain must fail loudly rather than quietly ship without it.
option(NAVIGATOR_REQUIRE_KEYCHAIN "Fail the configure if the OS keychain cannot be built" OFF)
if(NAVIGATOR_REQUIRE_KEYCHAIN AND NOT NAVIGATOR_HAS_KEYCHAIN)
    message(FATAL_ERROR "NAVIGATOR_REQUIRE_KEYCHAIN is ON but the OS keychain "
                        "could not be built (Linux: install libsecret-1-dev; "
                        "NAVIGATOR_KEYCHAIN must be ON).")
endif()
message(STATUS "Navigator: OS keychain ${NAVIGATOR_HAS_KEYCHAIN}")

# -------------------------------------------------------
# Sources
# -------------------------------------------------------
# Always-built sources. SITL sources (vsim/* + SimulatorWidget) are
# conditionally added below when sim_host is available, so Navigator
# degrades gracefully (FR-0d / FR-SIM-10).
set(GCS_SOURCES
    src/app/main.cpp
    src/app/ScreenGrab.cpp
    src/ui/main/MainStatusBar.cpp
    src/ui/main/MainToolbar.cpp
    src/ui/main/MainWindow.cpp
    src/comm/SerialManager.cpp
    src/comm/UdpManager.cpp
    src/comm/PortArbiter.cpp
    src/protocol/DroneProtocol.cpp
    src/protocol/NavlinkRouter.cpp
    src/protocol/TelemetryEngine.cpp
    src/protocol/CommandCodec.cpp
    src/params/ParamCatalog.cpp
    src/params/ParamCodec.cpp
    src/params/ParamClient.cpp
    src/params/ParamService.cpp
    src/params/ParamApplier.cpp
    src/params/ParamFile.cpp
    src/ui/widgets/ParamsPanel.cpp
    src/ui/widgets/ParamFileDialog.cpp
    src/ui/widgets/AttitudeWidget.cpp
    src/ui/widgets/HorizonHud.cpp
    src/ui/widgets/ImuPanel.cpp
    src/ui/widgets/VGauge.cpp
    src/ui/widgets/LogPanel.cpp
    src/ui/widgets/FaultsPanel.cpp
    src/ui/widgets/AttitudePanel.cpp
    src/ui/widgets/NumbersPanel.cpp
    src/ui/widgets/LogsPanel.cpp
    src/core/FaultsModel.cpp
    src/core/PmTiles.cpp
    src/core/PmTilesSource.cpp
    src/core/HttpRangeReader.cpp
    src/core/TileCache.cpp
    src/core/AsyncTileCache.cpp
    src/core/crc.cpp
    src/core/CommandRegistry.cpp
    src/core/ShortcutsManager.cpp
    src/core/ViewHistory.cpp
    src/core/CalibrationWizard.cpp
    src/core/BatteryCalib.cpp
    src/core/XferUploader.cpp
    src/ui/widgets/BatteryCalibDialog.cpp
    src/core/CsvExport.cpp
    src/core/Logger.cpp
    src/core/Notify.cpp
    src/core/ToastOverlay.cpp
    src/core/Theme.cpp
    src/core/Units.cpp
    src/ui/widgets/PacketAnalyzerWidget.cpp
    src/ui/main/SettingsWidget.cpp
    src/protocol/PacketDissector.cpp
    src/protocol/SecureLink.cpp
    src/protocol/LinkKeyStore.cpp
    src/protocol/KeyProvisioning.cpp
    src/protocol/PairingService.cpp
    src/protocol/KeyVault.cpp
    src/protocol/TimeSyncEstimator.cpp
    src/ui/widgets/PacketDetailWidget.cpp
    src/ui/widgets/HexView.cpp
    src/ui/widgets/PacketLogModel.cpp
    src/ui/widgets/PacketFilterExpr.cpp
    src/ui/widgets/PacketFilterProxy.cpp
    src/ui/widgets/RealTimeGraph.cpp
    src/core/SettingsManager.cpp
    src/core/SourceController.cpp
    src/replay/RecordSink.cpp
    src/replay/ReplaySource.cpp
    src/ui/widgets/FrequencyRibbon.cpp
    src/ui/widgets/LinkStatsPanel.cpp
    src/ui/widgets/RcChannelsWidget.cpp
    src/ui/widgets/StickGimbal.cpp
    src/ui/widgets/AuxSwitch.cpp
    src/ui/widgets/CalibrationWidget.cpp
    src/ui/widgets/MotorStatusWidget.cpp
    src/ui/widgets/Drone3DWidget.cpp
    src/ui/widgets/ControlLoopPlot.cpp
    src/ui/widgets/GyroNotchWidget.cpp
    src/ui/widgets/FailsafePanel.cpp
    src/ui/widgets/LinkSecurityPanel.cpp
    src/ui/widgets/MapWidget.cpp
    src/ui/widgets/PreflightWidget.cpp
    src/ui/widgets/CollapsibleSection.cpp
    src/ui/widgets/PerfWidget.cpp
    src/ui/widgets/ShortcutsEditorDialog.cpp
    src/ui/widgets/CommandPalette.cpp
    src/ui/widgets/RecentViewsOverlay.cpp
    src/ui/widgets/ReplayBar.cpp
    src/ui/widgets/AboutDialog.cpp
    src/audio/ChimeAudio.cpp   # UI notification chimes (silent stub w/o PulseAudio)
)

set(GCS_HEADERS
    src/ui/main/MainWindow.h
    src/comm/SerialManager.h
    src/comm/UdpManager.h
    src/comm/ITelemetrySource.h
    src/comm/SimSource.h
    src/protocol/DroneProtocol.h
    src/protocol/TelemetryEngine.h
    src/protocol/VehicleState.h
    src/protocol/CommandCodec.h
    src/params/ParamCatalog.h
    src/params/ParamCodec.h
    src/params/ParamClient.h
    src/params/ParamRoute.h
    src/params/ParamFile.h
    src/params/ParamService.h
    src/params/ParamApplier.h
    src/ui/widgets/ParamsPanel.h
    src/ui/widgets/ParamFileDialog.h
    src/protocol/ParamValueMsg.h
    src/ui/widgets/AttitudeWidget.h
    src/ui/widgets/GlPaintHost.h
    src/ui/widgets/NativeClip.h
    src/ui/widgets/ImuPanel.h
    src/ui/widgets/LogPanel.h
    src/ui/widgets/FaultsPanel.h
    src/ui/widgets/AttitudePanel.h
    src/ui/widgets/NumbersPanel.h
    src/ui/widgets/LogsPanel.h
    src/ui/widgets/HomePanelIds.h
    src/core/FaultsModel.h
    src/core/PmTiles.h
    src/core/PmTilesSource.h
    src/core/RangeReader.h
    src/core/HttpRangeReader.h
    src/core/TileCache.h
    src/core/AsyncTileCache.h
    src/core/Types.h
    src/core/crc.h
    src/core/Command.h
    src/core/CommandRegistry.h
    src/core/ShortcutsManager.h
    src/core/ViewHistory.h
    src/core/CalibrationWizard.h
    src/core/SourceController.h
    src/core/SourceState.h
    src/core/RollingStats.h
    src/core/CsvExport.h
    src/core/Logger.h
    src/core/Notify.h
    src/core/Theme.h
    src/core/ui/Buttons.h
    src/core/ui/WheelGuard.h
    src/ui/widgets/PacketAnalyzerWidget.h
    src/ui/main/SettingsWidget.h
    src/core/BatteryCalib.h
    src/core/XferUploader.h
    src/protocol/XferWireLink.h
    src/core/BatteryAlert.h
    src/ui/widgets/BatteryCalibDialog.h
    src/protocol/PacketDissector.h
    src/protocol/TimeSyncEstimator.h
    src/ui/widgets/PacketDetailWidget.h
    src/ui/widgets/HexView.h
    src/ui/widgets/PacketLogModel.h
    src/ui/widgets/PacketFilterExpr.h
    src/ui/widgets/PacketFilterProxy.h
    src/ui/widgets/RealTimeGraph.h
    src/core/SettingsManager.h
    src/replay/RecordFormat.h
    src/replay/RecordSink.h
    src/replay/ReplaySource.h
    src/ui/widgets/FrequencyRibbon.h
    src/ui/widgets/LinkStatsPanel.h
    src/ui/widgets/RcChannelsWidget.h
    src/ui/widgets/StickGimbal.h
    src/ui/widgets/AuxSwitch.h
    src/ui/widgets/CalibrationWidget.h
    src/ui/widgets/MotorStatusWidget.h
    src/ui/widgets/Drone3DWidget.h
    src/ui/widgets/ControlLoopPlot.h
    src/ui/widgets/MapWidget.h
    src/ui/widgets/PreflightWidget.h
    src/ui/widgets/CollapsibleSection.h
    src/core/Preflight.h
    src/ui/widgets/PerfWidget.h
    src/ui/widgets/ShortcutsEditorDialog.h
    src/ui/widgets/CommandPalette.h
    src/ui/widgets/RecentViewsOverlay.h
    src/ui/widgets/ReplayBar.h
    src/ui/widgets/AboutDialog.h
    src/audio/ChimeAudio.h
)

# SITL-only sources. These pull in vsim_iface.h from sim/host and
# can't compile without it. Added to the target only when the SITL SDK is
# present (see the NAVIGATOR_SITL block below).
#
# Navigator contains no physics and no firmware: the engine is loaded at
# runtime from libvayu_sitl and driven through its vtable (SitlModule), and
# the physics lives inside that module.
set(GCS_SITL_SOURCES
    src/autotune/Optimizer.cpp
    src/autotune/Cost.cpp
    src/autotune/Space.cpp
    src/autotune/AutotuneEngine.cpp
    src/autotune/RtosEval.cpp
    src/autotune/SysId.cpp
    src/autotune/AutotuneWorker.cpp
    src/autotune/BackendLocator.cpp
    src/ui/widgets/SimulatorWidget.cpp
    src/ui/widgets/SimViewPanel.cpp
    src/ui/widgets/SimVehiclePanel.cpp
    src/ui/widgets/SimWorldPanel.cpp
    src/ui/widgets/SimControlsPanel.cpp
    src/ui/widgets/SimAutotunePanel.cpp
    src/ui/widgets/GeometryEditorWidget.cpp
    src/ui/widgets/WorldEditorWidget.cpp
    src/ui/widgets/ContourMinimapWidget.cpp
    src/ui/widgets/SimHudWidget.cpp
    src/vsim/SimWorker.cpp
    src/vsim/VehicleJson.cpp
    src/vsim/UserPresets.cpp
    src/vsim/AirframePresets.cpp
    src/vsim/DroneModel.cpp
    src/vsim/SitlModule.cpp
    src/vsim/VfsDir.cpp
    src/vsim/SimPaths.cpp
    src/vsim/FlightEventLog.cpp
    src/vsim/SimRendererWidget.cpp
    src/vsim/PostFx.cpp
    src/vsim/FarTerrain.cpp
    src/vsim/TerrainMaterial.cpp
    src/vsim/MeshLoader.cpp
    src/vsim/WorldMeshBuilder.cpp
    src/vsim/ProceduralWorld.cpp
    src/vsim/ChunkStreamer.cpp
    src/vsim/procgen/Noise.cpp
    src/vsim/procgen/TerrainGen.cpp
    src/vsim/procgen/TerrainField.cpp
    src/vsim/procgen/WaterField.cpp
    src/vsim/procgen/GroundCover.cpp
    src/vsim/procgen/Vegetation.cpp
    src/vsim/procgen/TreeColliderWindow.cpp
    src/vsim/VegetationRenderer.cpp
    src/vsim/WaterRenderer.cpp
    src/vsim/WaterRipples.cpp
    src/vsim/procgen/WorldPresets.cpp
    src/vsim/procgen/Helipads.cpp
    src/vsim/MassProperties.cpp
    src/vsim/RcBridge.cpp
    src/vsim/TrainingCourse.cpp
    src/audio/PropAudio.cpp
)
set(GCS_SITL_HEADERS
    src/autotune/Optimizer.h
    src/autotune/Cost.h
    src/autotune/Space.h
    src/autotune/AutotuneEngine.h
    src/autotune/Rollout.h
    src/autotune/RtosEval.h
    src/autotune/BackendLocator.h
    src/autotune/SysId.h
    src/autotune/AutotuneWorker.h
    src/ui/widgets/SimulatorWidget.h
    src/ui/widgets/SimPanelsCommon.h
    src/ui/widgets/SimViewPanel.h
    src/ui/widgets/SimVehiclePanel.h
    src/ui/widgets/SimWorldPanel.h
    src/ui/widgets/SimControlsPanel.h
    src/ui/widgets/SimAutotunePanel.h
    src/ui/widgets/PendingCommand.h
    src/ui/widgets/CommandRetrier.h
    src/ui/widgets/PanelWidgets.h
    src/ui/widgets/GeometryEditorWidget.h
    src/ui/widgets/WorldEditorWidget.h
    src/ui/widgets/ContourMinimapWidget.h
    src/ui/widgets/SimHudWidget.h
    src/vsim/VsimTypes.h
    src/vsim/VehicleJson.h
    src/vsim/UserPresets.h
    src/vsim/FlightEventLog.h
    src/vsim/AirframePresets.h
    src/vsim/SimWorker.h
    src/vsim/SimRendererWidget.h
    src/vsim/PostFx.h
    src/vsim/MeshLoader.h
    src/vsim/WorldMeshBuilder.h
    src/vsim/ProceduralWorld.h
    src/vsim/ChunkStreamer.h
    src/vsim/ChunkWorkQueue.h
    src/vsim/procgen/ProcgenTypes.h
    src/vsim/procgen/EdgeTrack.h
    src/vsim/procgen/Noise.h
    src/vsim/procgen/Heightfield.h
    src/vsim/procgen/TerrainGen.h
    src/vsim/procgen/TerrainField.h
    src/vsim/procgen/WaterField.h
    src/vsim/procgen/GroundCover.h
    src/vsim/procgen/Flora.h
    src/vsim/procgen/Vegetation.h
    src/vsim/VegetationRenderer.h
    src/vsim/WaterRenderer.h
    src/vsim/WaterRipples.h
    src/vsim/procgen/WorldPresets.h
    src/vsim/MassProperties.h
    src/vsim/DroneModel.h
    src/vsim/RcBridge.h
    src/vsim/TrainingCourse.h
)

set(GCS_RESOURCES
    resources/resources.qrc
)

# -------------------------------------------------------
# Vegetation assets: the processed models and textures under assets/vegetation
# are embedded as a Qt resource (prefix /vegetation) inside one small static
# library, so the ~27 MB blob is compiled once and shared by Navigator and by
# the tests that load it. The file list is globbed at configure time.
# -------------------------------------------------------
set(VEG_ASSET_DIR "${CMAKE_CURRENT_SOURCE_DIR}/assets/vegetation")
file(GLOB_RECURSE VEG_ASSET_FILES CONFIGURE_DEPENDS
     "${VEG_ASSET_DIR}/*.vmesh" "${VEG_ASSET_DIR}/*.jpg"
     "${VEG_ASSET_DIR}/*.png" "${VEG_ASSET_DIR}/manifest.json")
add_library(navigator_vegetation STATIC
    src/vsim/VegetationAssets.cpp src/vsim/VegetationAssets.h)
target_include_directories(navigator_vegetation PUBLIC src/vsim)
target_link_libraries(navigator_vegetation PUBLIC Qt6::Core Qt6::Gui)
qt_add_resources(navigator_vegetation vegetation_assets
    PREFIX "/vegetation" BASE "${VEG_ASSET_DIR}" FILES ${VEG_ASSET_FILES})

# -------------------------------------------------------
# Executable
# -------------------------------------------------------
qt_add_executable(Navigator
    ${GCS_SOURCES}
    ${GCS_HEADERS}
    ${GCS_RESOURCES}
)

# Headers for the runtime-loaded SITL module. Defined here because the include
# block below expands it -- CMake reads top-down.
#
# Consuming a firmware RELEASE instead of this tree:
#   tar xzf vayu-sitl-sdk.tar.gz
#   cmake -S navigator -B build -DVAYU_SITL_SDK=$PWD/vayu-sitl-sdk/include
# then put lib/libvayu_sitl.so next to the Navigator executable, or point
# $VAYU_SITL_MODULE at it. The whole contract is that one .so and these two
# headers; nothing else from the firmware tree is needed to build or run.
#
# The module is searched for at runtime in this order (SitlModule.cpp):
# $VAYU_SITL_MODULE, beside the executable, ../lib, then a sibling build dir.
# A shipped module therefore wins over a stale dev build, and the env var wins
# over both.
# Where the firmware's SITL SDK lives. Two layouts are supported by the same
# source, so extracting this tree into its own repository needs no edit here:
#
#   monorepo          sim/host/sdk/ -- built from source alongside us
#   standalone repo   vayu-sitl-sdk/include/ -- an unpacked firmware release
#                     (tar xzf vayu-sitl-sdk.tar.gz at the repo root)
#
# Override the cache variable to point at an SDK unpacked anywhere else (its
# root or its include/).
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../sim/host/sdk/vayu_sitl_abi.h")
    set(_vayu_sitl_sdk_default "${CMAKE_CURRENT_SOURCE_DIR}/../sim/host/sdk")
else()
    set(_vayu_sitl_sdk_default "${CMAKE_CURRENT_SOURCE_DIR}/../vayu-sitl-sdk/include")
endif()
set(VAYU_SITL_SDK "${_vayu_sitl_sdk_default}"
    CACHE PATH "The firmware SITL SDK include dir (4 headers)")
# A release SDK is unpacked as <root>/{include,lib,bin}: accept the root too, so
# pointing the variable at the unpacked folder works as well as at its include/.
# A path that was set on purpose but holds no header is an error: building on
# with SITL silently off hides the mistake until the Simulator page is missing.
if(NAVIGATOR_SITL AND NOT EXISTS "${VAYU_SITL_SDK}/vayu_sitl_abi.h")
    if(EXISTS "${VAYU_SITL_SDK}/include/vayu_sitl_abi.h")
        set(VAYU_SITL_SDK "${VAYU_SITL_SDK}/include" CACHE PATH
            "The firmware SITL SDK include dir (4 headers)" FORCE)
        message(STATUS "Navigator: VAYU_SITL_SDK is an SDK root; using its include/")
    elseif(NOT "${VAYU_SITL_SDK}" STREQUAL "${_vayu_sitl_sdk_default}")
        message(FATAL_ERROR
            "VAYU_SITL_SDK=${VAYU_SITL_SDK} has no vayu_sitl_abi.h (looked in it "
            "and in its include/). Point it at the SDK's include directory, or "
            "pass -DNAVIGATOR_SITL=OFF for a GCS-only build.")
    endif()
endif()

# The parameter catalog of the pinned navlink, built into the app (the vehicle's
# table is checked against it by CRC; a different table is read-only).
# (A .qrc in the build tree: the file is generated outside the source tree.)
set(PARAMS_CATALOG_QRC ${CMAKE_CURRENT_BINARY_DIR}/params_catalog.qrc)
file(WRITE ${PARAMS_CATALOG_QRC}
"<RCC><qresource prefix=\"/params\"><file alias=\"params_catalog.json\">${NAVLINK_GEN}/params_catalog.json</file></qresource></RCC>\n")
target_sources(Navigator PRIVATE ${PARAMS_CATALOG_QRC})

target_include_directories(Navigator PRIVATE
    src
    src/core
    src/core/ui
    src/comm
    src/protocol
    src/params
    src/replay
    src/autotune
    src/ui/main
    src/ui/widgets
    src/vsim
    ${VAYU_SITL_SDK}   # the whole firmware-facing surface: the engine ABI, the
                       # wire structs, and the world-mesh file format
)

target_link_libraries(Navigator PRIVATE
    ZLIB::ZLIB      # PMTiles directories are gzip
    Qt6::Core
    Qt6::Widgets
    Qt6::SerialPort
    Qt6::Network
    Qt6::OpenGL
    Qt6::OpenGLWidgets
    Qt6::Concurrent
    navlink_codec   # NavLink v2 generated codec (PUBLIC include comes with it)
    navlink_sec     # secured-frame layer; only SecureLink.cpp includes it
)

# Surfaced in the About dialog (FR-UX-22).
if(NAVIGATOR_HAS_KEYCHAIN)
    target_sources(Navigator PRIVATE
        src/protocol/QtKeychainBackend.cpp src/protocol/QtKeychainBackend.h)
    target_include_directories(Navigator PRIVATE ${NAVIGATOR_KEYCHAIN_INCLUDES})
    target_link_libraries(Navigator PRIVATE qt6keychain)
    if(UNIX AND NOT APPLE)
        target_link_libraries(Navigator PRIVATE Qt6::DBus)
    endif()
    target_compile_definitions(Navigator PRIVATE NAVIGATOR_HAS_KEYCHAIN=1)
endif()
target_compile_definitions(Navigator PRIVATE
    NAVIGATOR_VERSION="${PROJECT_VERSION}")

# Optional propeller audio via PulseAudio (PipeWire-pulse works too). When the
# simple API isn't present we compile a silent stub, so this never blocks the
# build.
find_library(PULSE_LIB pulse)
find_library(PULSE_SIMPLE_LIB pulse-simple)
if(PULSE_LIB AND PULSE_SIMPLE_LIB)
    target_compile_definitions(Navigator PRIVATE HAVE_PULSE_SIMPLE)
    target_link_libraries(Navigator PRIVATE ${PULSE_LIB} ${PULSE_SIMPLE_LIB})
    message(STATUS "Navigator: prop audio enabled (PulseAudio)")
else()
    message(STATUS "Navigator: prop audio = silent stub (libpulse-simple not found)")
endif()

# -------------------------------------------------------
# SITL: the REAL vaios scheduler + firmware + in-process vsim physics in ONE
# deterministic stepper (no vsim_d daemon, no FIFO), shipped as libvayu_sitl
# and loaded at runtime. SimWorker drives it through the vtable in
# vayu_sitl_abi.h.
# -------------------------------------------------------
# The SITL engine is LOADED AT RUNTIME, not linked: Navigator compiles against
# two SDK headers and dlopens libvayu_sitl (see src/vsim/SitlModule.cpp). That
# is why nothing below builds or links a line of firmware.
#
# What this buys: the firmware ships on its own cadence, a firmware crash costs
# the simulator rather than the GCS, and the two can live in separate
# repositories. What it costs: the module has to be found at runtime, and a
# version mismatch is a load failure the UI has to report.
#
# VAYU_SITL_SDK is defined near the top, before the include block that uses it.
if(NAVIGATOR_SITL AND EXISTS "${VAYU_SITL_SDK}/vayu_sitl_abi.h")
    # assimp imports the airframe mesh for the geometry/MoI editor; it's
    # only needed on the SITL path, so it's found inside this gate.
    find_package(assimp REQUIRED)
    target_sources(Navigator PRIVATE ${GCS_SITL_SOURCES} ${GCS_SITL_HEADERS})
    target_link_libraries(Navigator PRIVATE assimp::assimp)
    if(WIN32)
        # RcBridge reads a USB transmitter as a WinMM joystick (joyGetPosEx).
        target_link_libraries(Navigator PRIVATE winmm)
    endif()
    target_compile_definitions(Navigator PRIVATE NAVIGATOR_HAS_SITL=1)
    # Grass/flora is opt-in: only then compile GpuGrass + the CPU flora scatter
    # and define the guard so the renderer/UI grass code is live (see the
    # NAVIGATOR_SIM_GRASS option). Off by default -> terrain renders grass-free.
    if(NAVIGATOR_SIM_GRASS)
        target_sources(Navigator PRIVATE
            src/vsim/GpuGrass.cpp
            src/vsim/procgen/Flora.cpp)
        target_compile_definitions(Navigator PRIVATE VAYU_SIM_GRASS=1)
        message(STATUS "Navigator: SITL grass/flora ON (VAYU_SIM_GRASS)")
    endif()
    message(STATUS "Navigator: SITL ON -- module loaded at runtime, SDK at ${VAYU_SITL_SDK}")
elseif(NOT NAVIGATOR_SITL)
    message(STATUS "Navigator: SITL OFF (NAVIGATOR_SITL=OFF) -- GCS-only build")
else()
    message(WARNING "Navigator: no SITL SDK at ${VAYU_SITL_SDK}; SITL features disabled")
endif()

# Platform-specific settings
if(APPLE)
    set_target_properties(Navigator PROPERTIES
        MACOSX_BUNDLE TRUE
        MACOSX_BUNDLE_GUI_IDENTIFIER com.vayu.gcs
        MACOSX_BUNDLE_BUNDLE_VERSION ${PROJECT_VERSION}
        MACOSX_BUNDLE_SHORT_VERSION_STRING ${PROJECT_VERSION}
    )
endif()

if(WIN32)
    set_target_properties(Navigator PROPERTIES WIN32_EXECUTABLE TRUE)
endif()

message(STATUS "Qt6 Navigator build configured")
message(STATUS "Qt6 version: ${Qt6_VERSION}")

# Workspace mock (docking prototype). Standalone; skipped unless Qt Advanced
# Docking System is found. See tools/workspace_mock/CMakeLists.txt.
# The dock library (navigator_workspace) is always configured; the option only
# controls the standalone demo app.
option(NAVIGATOR_WORKSPACE_MOCK "Build the docking/workspace mock app" ON)
add_subdirectory(tools/workspace_mock)

# The dock host is the window's only layout (src/ui/main/DockShell), so Qt
# Advanced Docking System is required (NAVIGATOR_FETCH_ADS, default ON, or an
# installed copy; see tools/workspace_mock/CMakeLists.txt).
if(NOT TARGET navigator_workspace)
    message(FATAL_ERROR "Qt Advanced Docking System is required: the docked "
                        "layout is Navigator's only layout. Use "
                        "-DNAVIGATOR_FETCH_ADS=ON (network), "
                        "-DFETCHCONTENT_SOURCE_DIR_ADS=<checkout> (offline) "
                        "or install it (CMAKE_PREFIX_PATH).")
endif()
target_sources(Navigator PRIVATE
    src/ui/main/DockShell.cpp src/ui/main/DockShell.h)
target_link_libraries(Navigator PRIVATE navigator_workspace navigator_vegetation)
if(UNIX AND NOT APPLE)
    # An installed copy keeps the dock library in lib/ beside the binary
    # (~/.local/opt/navigator/{Navigator,lib/}); BUILD_RPATH still holds the
    # build-tree library path, so running from the build dir keeps working.
    set_property(TARGET Navigator APPEND PROPERTY BUILD_RPATH "$ORIGIN/lib")
endif()
if(WIN32)
    # Windows loads the shared dock library from beside the exe.
    add_custom_command(TARGET Navigator POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
                $<TARGET_FILE:ads::qtadvanceddocking-qt6> $<TARGET_FILE_DIR:Navigator>)
endif()

# -------------------------------------------------------
# Unit tests (QtTest + ctest). On by default; -DNAVIGATOR_BUILD_TESTS=OFF
# to skip. Run with `ctest` from the build dir.
# -------------------------------------------------------
option(NAVIGATOR_BUILD_TESTS "Build Navigator unit tests" ON)
if(NAVIGATOR_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)

    # Only Navigator's own cases run here. The firmware's host tests used to be
    # dragged in by add_subdirectory(sim/host) and needed re-enabling by hand;
    # now that the engine is loaded rather than built, they belong to the
    # firmware build alone (vtest's [sitl] suite runs them from build_sitl).

    message(STATUS "Navigator: unit tests ON (ctest)")
endif()

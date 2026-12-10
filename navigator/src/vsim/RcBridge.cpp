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
#include "RcBridge.h"
#include "RcFrame.h"

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <mmsystem.h> // joyGetPosEx
#else
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#endif

#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include <algorithm>
#include <string>

#include <QDateTime>
#include <QDir>
#include <QElapsedTimer>
#include <QFile>
#include <QStandardPaths>

namespace {

// ---- the input device: the only I/O that differs by platform -------------
// io_t is an open UART (or, on Linux, a js device); readSome never blocks and
// returns bytes read, 0 for none right now, -1 for an error.
#ifdef _WIN32
using io_t = HANDLE;
const io_t kNoIo = INVALID_HANDLE_VALUE;

// A COM port in raw 8N1 at `baud`, reads that return at once (MAXDWORD read
// interval: the O_NONBLOCK + VMIN=VTIME=0 of termios). COM10 and up only open
// through the \\.\ device namespace, which COM1-9 accept too.
io_t openUart(const char *path, int baud) {
  const std::string dev = std::strncmp(path, "\\\\.\\", 4) == 0
                              ? std::string(path)
                              : std::string("\\\\.\\") + path;
  HANDLE h = CreateFileA(dev.c_str(), GENERIC_READ, 0, nullptr, OPEN_EXISTING,
                         0, nullptr);
  if (h == INVALID_HANDLE_VALUE)
    return kNoIo;
  DCB dcb{};
  dcb.DCBlength = sizeof dcb;
  dcb.BaudRate = (DWORD)baud;
  dcb.fBinary = TRUE;
  dcb.ByteSize = 8;
  dcb.Parity = NOPARITY;
  dcb.StopBits = ONESTOPBIT;
  dcb.fDtrControl = DTR_CONTROL_ENABLE;
  dcb.fRtsControl = RTS_CONTROL_ENABLE;
  COMMTIMEOUTS to = {MAXDWORD, 0, 0, 0, 0};
  if (!SetCommState(h, &dcb) || !SetCommTimeouts(h, &to)) {
    CloseHandle(h);
    return kNoIo;
  }
  return h;
}

long readSome(io_t h, char *buf, size_t n) {
  DWORD got = 0;
  return ReadFile(h, buf, (DWORD)n, &got, nullptr) ? (long)got : -1;
}

void closeIo(io_t h) { CloseHandle(h); }

QString ioError() { return QString("Win32 error %1").arg(GetLastError()); }
#else
using io_t = int;
const io_t kNoIo = -1;

long readSome(io_t fd, char *buf, size_t n) {
  const ssize_t r = ::read(fd, buf, n);
  if (r < 0)
    return errno == EAGAIN || errno == EWOULDBLOCK ? 0 : -1;
  return (long)r;
}

void closeIo(io_t fd) { ::close(fd); }

QString ioError() { return QString::fromLocal8Bit(::strerror(errno)); }
#endif

#ifndef _WIN32
// Linux joystick API event (linux/joystick.h), redeclared to avoid a
// kernel-header dependency.
struct js_event {
  uint32_t time;  // ms
  int16_t value;  // -32767..32767 for axes
  uint8_t type;   // 0x01 button, 0x02 axis, |0x80 = synthetic init
  uint8_t number; // axis/button index
};
constexpr uint8_t kJsButton = 0x01;
constexpr uint8_t kJsAxis = 0x02;

#endif

using rcframe::axisToUs;

#ifndef _WIN32
speed_t baudConst(int b) {
  switch (b) {
  case 9600:
    return B9600;
  case 19200:
    return B19200;
  case 38400:
    return B38400;
  case 57600:
    return B57600;
  case 115200:
    return B115200;
  case 230400:
    return B230400;
  // macOS has no B460800 / B921600; there the speed value is the rate itself.
  case 460800:
#ifdef B460800
    return B460800;
#else
    return 460800;
#endif
  case 921600:
#ifdef B921600
    return B921600;
#else
    return 921600;
#endif
  default:
    return B115200;
  }
}

// Open a serial port in raw mode at `baud` for reading CSV RC frames.
int openUart(const char *path, int baud) {
  int fd = ::open(path, O_RDONLY | O_NOCTTY | O_NONBLOCK);
  if (fd < 0)
    return -1;
  struct termios tio;
  if (::tcgetattr(fd, &tio) == 0) {
    ::cfmakeraw(&tio);
    const speed_t sp = baudConst(baud);
    ::cfsetispeed(&tio, sp);
    ::cfsetospeed(&tio, sp);
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0;
    ::tcsetattr(fd, TCSANOW, &tio);
  }
  return fd;
}
#endif

} // namespace

RcBridge::RcBridge(QObject *parent) : QThread(parent) {
  // Default 1:1 mapping: func f ← axis f, no invert.
  for (int f = 0; f < 5; ++f) {
    mapAxis_[f] = f;
    mapInv_[f] = 0;
    mapHalf_[f] = 0;
  }
}

void RcBridge::setMapping(int func, int axis, bool invert, bool halfRange) {
  if (func < 0 || func >= 5)
    return;
  mapAxis_[func].store(axis, std::memory_order_relaxed);
  mapInv_[func].store(invert ? 1 : 0, std::memory_order_relaxed);
  mapHalf_[func].store(halfRange ? 1 : 0, std::memory_order_relaxed);
}

RcBridge::~RcBridge() {
  requestStop();
  // Must be fully stopped before ~QThread, else Qt qFatal()s with "QThread:
  // Destroyed while thread is still running" (the SIGABRT seen on app exit if
  // the run loop is mid-blocking-read). Force it down if it won't stop, same as
  // the sim/autotune threads do.
  if (isRunning() && !wait(500)) {
    terminate();
    wait(1000);
  }
#ifdef _WIN32
  if (pipe_)
    CloseHandle(pipe_);
#else
  if (master_fd_ >= 0)
    ::close(master_fd_);
#endif
}

#ifdef _WIN32
// A named pipe stands in for the pty. Outbound byte pipe, one instance, in
// PIPE_NOWAIT mode so that neither waiting for the firmware to connect nor a
// full buffer can stall the 50 Hz loop -- the pty's O_NONBLOCK. The firmware's
// feeder opens it by path, exactly as it opens a tty.
bool RcBridge::openPty(QString *err) {
  slave_path_ = QStringLiteral("\\\\.\\pipe\\vayu_rc_%1").arg(GetCurrentProcessId());
  HANDLE h = CreateNamedPipeW(
      reinterpret_cast<LPCWSTR>(slave_path_.utf16()), PIPE_ACCESS_OUTBOUND,
      PIPE_TYPE_BYTE | PIPE_NOWAIT, 1, 4096, 4096, 0, nullptr);
  if (h == INVALID_HANDLE_VALUE) {
    if (err)
      *err = QString("RC pipe setup failed: %1").arg(ioError());
    slave_path_.clear();
    return false;
  }
  pipe_ = h;
  return true;
}

// Accept the firmware's connection if it has (re)opened the pipe, then write.
// When it closes its end (the feeder reopens after an error), the pipe is
// disconnected so the next open can connect -- otherwise the one instance
// would stay taken by a reader that is gone.
void RcBridge::writeOut(const char *buf, int n) {
  if (!pipe_)
    return;
  if (!ConnectNamedPipe(pipe_, nullptr)) {
    const DWORD e = GetLastError();
    if (e == ERROR_NO_DATA) { // the reader went away
      DisconnectNamedPipe(pipe_);
      return;
    }
    if (e != ERROR_PIPE_CONNECTED)
      return; // ERROR_PIPE_LISTENING: no reader yet, drop the frame
  }
  DWORD w = 0;
  if (!WriteFile(pipe_, buf, (DWORD)n, &w, nullptr) &&
      GetLastError() == ERROR_NO_DATA)
    DisconnectNamedPipe(pipe_);
  // A full pipe writes nothing: the frame is dropped, the next is 20 ms away.
}
#else
bool RcBridge::openPty(QString *err) {
  master_fd_ = ::posix_openpt(O_RDWR | O_NOCTTY);
  if (master_fd_ < 0 || ::grantpt(master_fd_) != 0 ||
      ::unlockpt(master_fd_) != 0) {
    if (err)
      *err = QString("pty setup failed: %1").arg(::strerror(errno));
    if (master_fd_ >= 0) {
      ::close(master_fd_);
      master_fd_ = -1;
    }
    return false;
  }
  const char *sn = ::ptsname(master_fd_);
  if (!sn) {
    if (err)
      *err = QStringLiteral("ptsname failed");
    ::close(master_fd_);
    master_fd_ = -1;
    return false;
  }
  slave_path_ = QString::fromLocal8Bit(sn);
  return true;
}
#endif

void RcBridge::requestStop() { stop_.store(true, std::memory_order_release); }

void RcBridge::run() {
  stop_.store(false, std::memory_order_release);

  // Throttle idles low; everything else centered until the device reports.
  axis_.fill(0);
  axis_[2] = -32767;
  button_.fill(0);

  // Effective source actually open: Joystick, Uart, or kSrcNone (no device →
  // neutral frames). The Uart source resolves to kSrcNone until the UI calls
  // setUartConnected(true), so the sim never opens the board's tty on its own.
  constexpr int kSrcNone = -2;
  int cur_src = -99; // last effective source opened (force first (re)open)
  io_t fd = kNoIo;   // uart (or Linux js) device; the pty/pipe is separate
#ifdef _WIN32
  int js_index = -1; // WinMM joystick number for the Joystick source
#endif
  // Selected joystick/UART that failed to open, or was open and then vanished
  // (unplugged). While set we send NO_SIGNAL (failsafe) and retry the open
  // every kReopenMs (hotplug back).
  bool src_lost = false;
  constexpr int kReopenMs = 500;
  int reopen_wait_ms = 0;
  rcframe::LineAssembler uasm; // UART CSV line accumulator
  // Last UART-parsed channels, held between frames.
  int u_roll = 1500, u_pitch = 1500, u_thr = 1000, u_yaw = 1500, u_arm = 1500;
  int u_ch6 = 1000; // transmitter's ch6 (acro switch); 1000 = stabilise default
  // UART link health. The transmitter bridge sends NO_SIGNAL when its radio
  // is off; a dead port or a stalled stream is treated the same once no valid
  // frame has arrived for kUartStaleMs (the firmware feeder's own rule).
  constexpr int kUartStaleMs = 500;
  int uart_quiet_ms = 0;
  bool uart_nosig = false;

  // Optional timestamped raw-line log of the UART stream (setUartLog), for
  // finding out why a real transmitter arms slowly or flakily. Times are ms
  // since the thread started and have the 20 ms resolution of the read tick.
  QElapsedTimer clk;
  clk.start();
  QFile ulogFile;
  bool ulogCapped = false; // hit the size cap: stay closed until switched off
  long st_ok = 0, st_rej = 0, st_junk = 0, st_drop = 0, st_nosig = 0;
  long st_bytes = 0, st_fwd = 0;
  int st_maxgap = 0;
  qint64 lastGoodMs = -1, nextStatMs = 1000;
  int lastArmSent = -1;
  bool wasStale = false;
  constexpr qint64 kUartLogCap = 32LL * 1024 * 1024;
  constexpr int kGapLogMs = 60; // a frame is due every ~20 ms

  auto ulog = [&](const char *kind, const std::string &text) {
    if (!ulogFile.isOpen())
      return;
    const QByteArray ln = QByteArray::number(clk.elapsed()) + '\t' + kind +
                          '\t' + QByteArray::fromStdString(text) + '\n';
    ulogFile.write(ln);
    if (ulogFile.size() > kUartLogCap) {
      ulogFile.write("# size cap reached, logging stopped\n");
      ulogFile.close();
      ulogCapped = true;
      emit logLine(QStringLiteral("RC: UART log hit its size cap, stopped"));
    }
  };
  auto closeUlog = [&] {
    if (ulogFile.isOpen())
      ulogFile.close();
  };
  auto openUlog = [&](const QString &path, int baud) {
    QDir d(QStandardPaths::writableLocation(QStandardPaths::AppDataLocation) +
           QStringLiteral("/rc_uart"));
    d.mkpath(QStringLiteral("."));
    ulogFile.setFileName(
        d.filePath(QStringLiteral("rc_uart_%1.log")
                       .arg(QDateTime::currentDateTime().toString(
                           QStringLiteral("yyyyMMdd_HHmmss")))));
    if (!ulogFile.open(QIODevice::WriteOnly | QIODevice::Truncate)) {
      ulogCapped = true; // do not retry every tick
      emit logLine(QStringLiteral("RC: cannot write UART log %1")
                       .arg(ulogFile.fileName()));
      return;
    }
    ulogFile.write(QStringLiteral("# rc uart log, started %1, %2 @ %3\n"
                                  "# ms\tkind\ttext   (kinds: OK REJECT "
                                  "JUNK DROP NOSIG GAP STALE ARM STAT)\n")
                       .arg(QDateTime::currentDateTime().toString(Qt::ISODate),
                            path)
                       .arg(baud)
                       .toUtf8());
    emit logLine(
        QStringLiteral("RC: UART raw log -> %1").arg(ulogFile.fileName()));
    lastGoodMs = -1;
    nextStatMs = clk.elapsed() + 1000;
  };

  // One complete line from the transmitter bridge.
  auto handleUartLine = [&](const std::string &line) {
    switch (rcframe::classifyLine(line)) {
    case rcframe::Line::NoSignal:
      uart_nosig = true;
      ++st_nosig;
      ulog("NOSIG", "");
      break;
    case rcframe::Line::Frame: {
      int v[8];
      const int n = rcframe::parseStrictFrame(line, v);
      if (n == 0) { // truncated, shifted or out of range: not a frame
        ++st_rej;
        ulog("REJECT", rcframe::escapeRaw(line));
        break;
      }
      u_roll = std::clamp(v[0], 1000, 2000);
      u_pitch = std::clamp(v[1], 1000, 2000);
      u_thr = std::clamp(v[2], 1000, 2000);
      u_yaw = std::clamp(v[3], 1000, 2000);
      u_arm = std::clamp(v[4], 1000, 2000);
      if (n >= 6)
        u_ch6 = std::clamp(v[5], 1000, 2000);
      uart_nosig = false;
      uart_quiet_ms = 0;
      ++st_ok;
      const qint64 now = clk.elapsed();
      if (lastGoodMs >= 0) {
        const int gap = (int)(now - lastGoodMs);
        st_maxgap = std::max(st_maxgap, gap);
        if (gap > kGapLogMs)
          ulog("GAP", std::to_string(gap) + " ms since the previous frame");
      }
      lastGoodMs = now;
      ulog("OK", rcframe::escapeRaw(line));
      break;
    }
    case rcframe::Line::Junk:
      ++st_junk;
      ulog("JUNK", rcframe::escapeRaw(line));
      break;
    }
  };

  auto mark_lost = [&](const QString &why) {
    if (src_lost)
      return;
    src_lost = true;
    reopen_wait_ms = 0;
    emit logLine(
        QString("RC: joystick lost (%1) — NO_SIGNAL, retrying").arg(why));
  };

  // Open the selected joystick (Linux: evdev path; Windows: WinMM number).
  // Sets fd / js_index on success.
  auto try_open_js = [&](const QString &path) -> bool {
#ifdef _WIN32
    bool ok = false;
    const int idx = path.toInt(&ok);
    JOYINFOEX ji{};
    ji.dwSize = sizeof ji;
    ji.dwFlags = JOY_RETURNALL;
    if (ok && joyGetPosEx((UINT)idx, &ji) == JOYERR_NOERROR) {
      js_index = idx;
      return true;
    }
    return false;
#else
    fd = ::open(path.toLocal8Bit().constData(), O_RDONLY | O_NONBLOCK);
    return fd >= 0;
#endif
  };

  auto close_src = [&]() {
    if (fd != kNoIo) {
      closeIo(fd);
      fd = kNoIo;
    }
#ifdef _WIN32
    js_index = -1;
#endif
  };

  while (!stop_.load(std::memory_order_acquire)) {
    const int sel = source_.load(std::memory_order_acquire);
    // Gate the Uart source behind the explicit connect flag.
    const int want =
        (sel == Uart && !uartConnected_.load(std::memory_order_acquire))
            ? kSrcNone
            : sel;

    // Raw-line log: open while the Uart source is live and the user wants it.
    if (!(uartLog_.load(std::memory_order_acquire) && want == Uart)) {
      closeUlog();
      ulogCapped = false;
    } else if (!ulogFile.isOpen() && !ulogCapped) {
      QString lp;
      int lb;
      {
        QMutexLocker lk(&cfg_mtx_);
        lp = uart_path_;
        lb = uart_baud_;
      }
      openUlog(lp, lb);
    }

    // (Re)open the input device when the effective source changes. master_fd_
    // (the pty the firmware reads) stays put, so switching source is seamless.
    if (want != cur_src) {
      close_src();
      src_lost = false;
      uart_nosig = false;
      uart_quiet_ms = 0;
      uasm.reset();
      QString path;
      int baud;
      {
        QMutexLocker lk(&cfg_mtx_);
        path = (want == Uart) ? uart_path_ : js_path_;
        baud = uart_baud_;
      }
      if (want == kSrcNone) {
        // No device claimed — stream neutral frames, hold the port free.
        emit logLine(QStringLiteral("RC: UART disconnected — neutral frames"));
        axis_.fill(0);
        axis_[2] = -32767;
        button_.fill(0);
      } else if (want == Uart) {
        fd = openUart(path.toLocal8Bit().constData(), baud);
        if (rcframe::sourceLostAtOpen(true, fd != kNoIo)) {
          // Selected but unopenable: a lost source (NO_SIGNAL, retry), never
          // a live neutral link.
          src_lost = true;
          reopen_wait_ms = kReopenMs;
          emit logLine(
              QString("RC: cannot open UART %1 (%2) — NO_SIGNAL, retrying")
                  .arg(path, ioError()));
        } else {
          uasm.reset();
          lastGoodMs = -1;
          emit logLine(QString("RC: UART %1 @ %2 → %3")
                           .arg(path)
                           .arg(baud)
                           .arg(slave_path_));
        }
      } else {
        // Windows: a joystick number polled with WinMM; "open" = it answers.
        const bool opened = try_open_js(path);
        if (rcframe::sourceLostAtOpen(true, opened)) {
          src_lost = true;
          reopen_wait_ms = kReopenMs;
#ifdef _WIN32
          emit logLine(
              QString("RC: no joystick %1 — NO_SIGNAL, retrying").arg(path));
#else
          emit logLine(QString("RC: cannot open %1 (%2) — NO_SIGNAL, retrying")
                           .arg(path, ::strerror(errno)));
#endif
        } else {
#ifdef _WIN32
          emit logLine(QString("RC: joystick %1 → %2").arg(path, slave_path_));
#else
          emit logLine(QString("RC: reading %1 → %2").arg(path, slave_path_));
#endif
        }
        axis_.fill(0);
        axis_[2] = -32767;
        button_.fill(0);
      }
      cur_src = want;
    }

    const bool en = enabled_.load(std::memory_order_acquire);
    int roll, pitch, thr, yaw, arm;

    if (want == Uart) {
      // Drain available bytes, split on newlines, parse the latest frame.
      if (fd == kNoIo && src_lost && rcframe::reopenDue(reopen_wait_ms, 20, kReopenMs)) {
        QString path;
        int baud;
        {
          QMutexLocker lk(&cfg_mtx_);
          path = uart_path_;
          baud = uart_baud_;
        }
        fd = openUart(path.toLocal8Bit().constData(), baud);
        if (fd != kNoIo) {
          src_lost = false;
          uart_nosig = true; // no signal until the first valid frame
          uart_quiet_ms = 0;
          uasm.reset();
          lastGoodMs = -1;
          ulog("OPEN", "port back");
          emit logLine(QString("RC: UART %1 back").arg(path));
        }
      }
      if (fd != kNoIo) {
        char b[256];
        long r;
        uart_quiet_ms += 20;
        while ((r = readSome(fd, b, sizeof(b))) > 0) {
          st_bytes += r;
          for (long i = 0; i < r; ++i) {
            std::string line;
            switch (uasm.push(b[i], &line)) {
            case rcframe::Feed::None:
              break;
            case rcframe::Feed::Dropped:
              ++st_drop;
              ulog("DROP", "line longer than 128 chars discarded");
              break;
            case rcframe::Feed::Line:
              handleUartLine(line);
              break;
            }
          }
        }
        if (r < 0) { // port gone (adapter unplugged): stop reading it
          emit logLine(QString("RC: UART read failed (%1) — NO_SIGNAL")
                           .arg(ioError()));
          closeIo(fd);
          fd = kNoIo;
          uart_nosig = true;
        }
      }
      roll = en ? u_roll : 1500;
      pitch = en ? u_pitch : 1500;
      thr = en ? u_thr : 1000;
      yaw = en ? u_yaw : 1500;
      arm = en ? u_arm : rcframe::kNeutralArmUs;
      emit axesUpdated({}, {}); // no per-axis breakdown for a CSV source
    } else {
      // Joystick: pump events, then map axes/buttons to channels.
#ifdef _WIN32
      // WinMM reports state, not events: poll it. Axes X Y Z R U V come as
      // 0..65535 and are centred onto the js range (-32767..32767).
      if (js_index >= 0 && !src_lost) {
        JOYINFOEX ji{};
        ji.dwSize = sizeof ji;
        ji.dwFlags = JOY_RETURNALL;
        if (joyGetPosEx((UINT)js_index, &ji) == JOYERR_NOERROR) {
          const DWORD pos[6] = {ji.dwXpos, ji.dwYpos, ji.dwZpos,
                                ji.dwRpos, ji.dwUpos, ji.dwVpos};
          for (int i = 0; i < 6; ++i)
            axis_[i] = std::clamp((int)pos[i] - 32767, -32767, 32767);
          for (int i = 0; i < (int)button_.size(); ++i)
            button_[i] = (ji.dwButtons >> i) & 1u;
        } else {
          mark_lost(QStringLiteral("joyGetPosEx failed"));
        }
      }
      if (src_lost && rcframe::reopenDue(reopen_wait_ms, 20, kReopenMs)) {
        QString path;
        {
          QMutexLocker lk(&cfg_mtx_);
          path = js_path_;
        }
        if (try_open_js(path)) {
          src_lost = false;
          axis_.fill(0);
          axis_[2] = -32767;
          button_.fill(0);
          emit logLine(QString("RC: joystick %1 back").arg(path));
        }
      }
#else
      if (fd >= 0) {
        js_event e;
        ssize_t r;
        while ((r = ::read(fd, &e, sizeof(e))) == (ssize_t)sizeof(e)) {
          if ((e.type & kJsAxis) && e.number < axis_.size())
            axis_[e.number] = e.value;
          else if ((e.type & kJsButton) && e.number < button_.size())
            button_[e.number] = e.value;
        }
        // r < 0 with a real errno (ENODEV on unplug) or r == 0 (EOF): the
        // device is gone. Close it; the retry below reopens on hotplug.
        if (r < 0 ? rcframe::deviceLostErrno(errno) : r == 0) {
          const QString why = r < 0 ? ioError() : QStringLiteral("EOF");
          closeIo(fd);
          fd = kNoIo;
          mark_lost(why);
        }
      } else if (src_lost &&
                 rcframe::reopenDue(reopen_wait_ms, 20, kReopenMs)) {
        QString path;
        {
          QMutexLocker lk(&cfg_mtx_);
          path = js_path_;
        }
        if (try_open_js(path)) {
          src_lost = false;
          axis_.fill(0);
          axis_[2] = -32767;
          button_.fill(0);
          emit logLine(QString("RC: joystick %1 back").arg(path));
        }
      }
#endif
      auto chan = [&](int f) {
        const int src = mapAxis_[f].load(std::memory_order_relaxed);
        const bool inv = mapInv_[f].load(std::memory_order_relaxed) != 0;
        if (src >= kButtonBase) { // button source: pressed → 2000
          const int b = src - kButtonBase;
          bool on =
              (b >= 0 && b < (int)button_.size()) ? button_[b] != 0 : false;
          if (inv)
            on = !on;
          return on ? 2000 : 1000;
        }
        const int raw = (src >= 0 && src < (int)axis_.size()) ? axis_[src] : 0;
        if (f == Throttle)
          return rcframe::throttleToUs(
              raw, inv, mapHalf_[f].load(std::memory_order_relaxed) != 0);
        return axisToUs(raw, inv);
      };
      roll = en ? chan(0) : 1500;
      pitch = en ? chan(1) : 1500;
      thr = en ? chan(2) : 1000; // idle when disabled
      yaw = en ? chan(3) : 1500;
      arm = en ? chan(4) : rcframe::kNeutralArmUs;

      QVector<int> au;
      au.reserve(6);
      for (int i = 0; i < 6; ++i)
        au.push_back(axisToUs(axis_[i], false));
      QVector<int> bu;
      bu.reserve(4);
      for (int i = 0; i < 4; ++i)
        bu.push_back(button_[i] ? 1 : 0);
      emit axesUpdated(au, bu);
    }

    // No link: the fault-injected link loss or a vanished joystick. Send
    // NO_SIGNAL instead of channels (and never an arm value).
    const bool uartLost =
        want == Uart && (uart_nosig || uart_quiet_ms >= kUartStaleMs);
    const bool noSignal = rcframe::noSignalNow(
        linkLost_.load(std::memory_order_acquire), en, src_lost, uartLost);
    arm = rcframe::resolveArm(noSignal, en, want != kSrcNone,
                              armOverride_.load(std::memory_order_relaxed),
                              arm);
    if (noSignal)
      arm = 1500; // readout only; not sent

    if (want == Uart && ulogFile.isOpen()) {
      ++st_fwd;
      if (arm != lastArmSent) {
        ulog("ARM", std::to_string(lastArmSent) + " -> " + std::to_string(arm) +
                        " thr=" + std::to_string(thr) +
                        (noSignal ? " (no signal, not sent)" : ""));
        lastArmSent = arm;
      }
      const bool stale = uart_quiet_ms >= kUartStaleMs;
      if (stale != wasStale) {
        ulog("STALE", stale ? "no valid frame for 500 ms" : "frames resumed");
        wasStale = stale;
      }
      const qint64 tNow = clk.elapsed();
      if (tNow >= nextStatMs) {
        char sb[160];
        std::snprintf(sb, sizeof sb,
                      "ok=%ld rej=%ld junk=%ld drop=%ld nosig=%ld bytes=%ld "
                      "fwd=%ld maxgap=%d ms thr=%d arm=%d",
                      st_ok, st_rej, st_junk, st_drop, st_nosig, st_bytes,
                      st_fwd, st_maxgap, thr, arm);
        ulog("STAT", sb);
        st_ok = st_rej = st_junk = st_drop = st_nosig = st_bytes = st_fwd = 0;
        st_maxgap = 0;
        nextStatMs = tNow + 1000;
      }
    }

    // CSV frame: roll,pitch,throttle,yaw,arm,ch6  (feeder fills 7..13 = 1500).
    // ch6 carries the acro/angle flight-mode toggle (firmware: > 1500 = acro).
    // In UART mode the transmitter's physical ch6 switch is authoritative (just
    // like real RC); the Acro checkbox drives it only for the generated source.
    const int ch6 = (want == Uart)
                        ? (en ? u_ch6 : 1000)
                        : (acro_.load(std::memory_order_relaxed) ? 2000 : 1000);
    const std::string frame =
        rcframe::formatFrame(noSignal, roll, pitch, thr, yaw, arm, ch6);
    const int n = (int)frame.size();
    const char *buf = frame.c_str();
#ifdef _WIN32
    if (n > 0)
      writeOut(buf, n);
#else
    if (master_fd_ >= 0 && n > 0) {
      const ssize_t w = ::write(master_fd_, buf, (size_t)n);
      (void)w; // pty buffer full → drop frame; next one is along in 20 ms
    }
#endif
    emit channelsUpdated(roll, pitch, thr, yaw, arm, ch6);

    msleep(20); // ~50 Hz
  }

  closeUlog();
  close_src();
  emit logLine(QStringLiteral("RC: stopped"));
}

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
#pragma once

#include <QString>
#include <QWidget>
#include <functional>

class QLabel;
class QPushButton;

// Settings > Link security: whether this link is secured, which key it uses,
// and the two actions that need the USB cable (pair, clear). It shows what the
// engine tells it and asks for confirmation; it holds no key and does no
// crypto. State comes from SecureLink::State as an int.
class LinkSecurityPanel : public QWidget {
  Q_OBJECT

public:
  explicit LinkSecurityPanel(QWidget *parent = nullptr);

  // SecureLink::State of the link.
  void setState(int state);
  // The key in use (keyId "A1B2-C3D4"; fingerprint is four words, or empty
  // while the vehicle it belongs to is not known).
  void setKeyInfo(bool hasKey, const QString &keyId, const QString &fingerprint,
                  bool downgrade);
  // Where the wanted key is coming from: fetch is KeyVault::FetchResult as an
  // int, or -1 while it is being fetched. Locked shows the message with a
  // Retry button (the keyring must be unlocked first); Ok clears it.
  void setKeyStoreStatus(int fetch, const QString &text);
  // Result text of a pairing or clear attempt; ok colours it. Frees the
  // buttons.
  void showResult(const QString &text, bool ok);

  // Asked before a key is replaced or removed: (title, text) -> go ahead?
  // Default is a message box. Tests replace it.
  std::function<bool(const QString &, const QString &)> confirm;

  bool busy() const { return m_busy; }
  QString bannerText() const;
  QString resultText() const;

signals:
  void pairRequested();
  void clearRequested();
  void retryKeyRequested();

private:
  void refresh();
  void onPair();
  void onClear();

  QLabel *m_banner = nullptr;
  QLabel *m_downgrade = nullptr;
  QLabel *m_keyId = nullptr;
  QLabel *m_fingerprint = nullptr;
  QLabel *m_result = nullptr;
  QLabel *m_keystore = nullptr;
  QPushButton *m_retryBtn = nullptr;
  QPushButton *m_pairBtn = nullptr;
  QPushButton *m_clearBtn = nullptr;

  int m_state = 0;
  bool m_hasKey = false;
  QString m_keyIdText;
  bool m_busy = false;
  bool m_downgradeSeen = false;
};

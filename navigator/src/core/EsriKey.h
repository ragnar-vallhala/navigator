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

// The Esri (ArcGIS) API key for the satellite and street tiles outside India.
// Pure string rules, no GUI or network, so they are unit tested.
//
// The key is a secret of the person using the app. It is read at run time (a
// file in the user's config folder, or an environment variable), never kept in
// the source, and it must not reach a log, an error message on screen or a
// message anyone else could see: Qt's network errors can contain the request
// URL, and the key travels in that URL (Esri's tile service takes it as the
// `token` query parameter), so every text that may hold one goes through
// redact() before it is stored or shown.

#include <string>
#include <string_view>

namespace esrikey {

// The placeholder in a layer's URL template that the key replaces.
constexpr const char *kPlaceholder = "{key}";

// What the text redact() puts in place of the key.
constexpr const char *kMask = "***";

// A key as written in a file or an environment variable: surrounding white
// space (the newline an editor adds) is dropped. Anything that cannot be a key
// (empty, white space inside, a character outside letters, digits and
// `-_.=~`, or very long) gives "", which means "no key": the app then uses
// the layer's keyless fallback, it does not send half a key.
inline std::string parse(std::string_view text) {
  const auto isSpace = [](char c) {
    return c == ' ' || c == '\t' || c == '\r' || c == '\n';
  };
  size_t b = 0, e = text.size();
  while (b < e && isSpace(text[b]))
    ++b;
  while (e > b && isSpace(text[e - 1]))
    --e;
  const std::string_view k = text.substr(b, e - b);
  if (k.empty() || k.size() > 512)
    return {};
  for (const char c : k) {
    const bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                    (c >= '0' && c <= '9') || c == '-' || c == '_' ||
                    c == '.' || c == '=' || c == '~';
    if (!ok)
      return {};
  }
  return std::string(k);
}

// True when the template wants a key.
inline bool needsKey(std::string_view tmpl) {
  return tmpl.find(kPlaceholder) != std::string_view::npos;
}

// The template with the key put in (every placeholder).
inline std::string withKey(std::string tmpl, std::string_view key) {
  const std::string ph = kPlaceholder;
  for (size_t p = tmpl.find(ph); p != std::string::npos;
       p = tmpl.find(ph, p + key.size()))
    tmpl.replace(p, ph.size(), key);
  return tmpl;
}

// The text with every occurrence of the key replaced by kMask, so it can be
// logged or shown. An empty key changes nothing.
inline std::string redact(std::string text, std::string_view key) {
  if (key.empty())
    return text;
  const std::string mask = kMask;
  for (size_t p = text.find(key); p != std::string::npos;
       p = text.find(key, p + mask.size()))
    text.replace(p, key.size(), mask);
  return text;
}

} // namespace esrikey

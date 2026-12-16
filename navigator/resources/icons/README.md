# Navigator icons

Navigator's own icons, one SVG per file. They are drawn for this project: do
not copy or trace icons from a third-party set.

## Use

```cpp
#include "core/ui/Icons.h"

action->setIcon(ui::icon(ui::Icon::FolderOpen));           // theme tint
button->setIcon(ui::icon(ui::Icon::Play, {Theme::kAccent})); // other colour
label->setPixmap(ui::iconPixmap(ui::Icon::Imu, Theme::kAccent, 16,
                                devicePixelRatioF()));
```

`ui::icon` tints normal, disabled and selected states (`ui::IconTint`) and
draws the vectors at the size and screen scale asked for.

## Naming

Lower case, words joined by `-` (`folder-open.svg`). Name the picture or the
action, not the place it is used. The enum entry is the same words in
CamelCase (`FolderOpen`).

## Grid and style

- 24x24 grid. Keep the shapes within 2..22, so that the stroke is not clipped.
- 2 unit stroke, round caps and joins, no fill.
- Exception: the media transport icons (`play`, `pause`, `stop`, `step-*`,
  `skip-*`), the `live` centre and the small dots are filled.
- One colour only. The files say `currentColor`; the app picks the colour.
- They must read at 16 px: few strokes, gaps of 2 units or more where possible.

Every file starts with the same root element:

```xml
<svg xmlns="http://www.w3.org/2000/svg" width="24" height="24" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round">
```

## Supported SVG

`Icons.cpp` reads a small subset itself, so the app needs no QtSvg:

- `line`, `polyline`, `polygon`, `rect` (with `rx`), `circle`, `ellipse`, `path`.
- `fill="currentColor"` (or `"none"`) on an element; no other styling.
- Path commands `M L H V C Q A Z`, absolute or relative. An arc's rotation
  must be 0, and its two flags need a space between them.
- No groups, transforms, styles or comments inside an element.

Anything else makes the file fail to load, and `tst_icons` fails.

## Add an icon

1. Add `<name>.svg` here.
2. Add `X(Name, "name")` to `NAVIGATOR_ICON_LIST` in `src/core/ui/Icons.h`.
3. Build and run `ctest -R tst_icons`.

#!/usr/bin/env python3
# Copyright (C) 2026 NAVRobotec Pvt Ltd
# Author: Ragnar Vallhala
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Find shell variables a workflow's `run:` blocks use but never set.

A step that only runs on a tag (or any other event a dry run does not reach)
can hide a mistyped name: under `set -u` it fails on the tag, not before. This
reads every bash `run:` block of a workflow, and reports each $name or ${name}
that is not assigned in the same block, not an env key of the step, its job or
the workflow, and not a runner/GitHub variable. It also runs `bash -n` on each
block. PowerShell steps are skipped. Names with a default (${x:-..}, ${x:+..},
${x-..}) are fine under set -u and are not reported.

    lint-workflow-vars.py WORKFLOW.yml...      exit 1 when anything is found
"""
import re
import subprocess
import sys

import yaml

KNOWN = re.compile(
    r"^(GITHUB_.*|RUNNER_.*|CI|HOME|PATH|PWD|USER|SHELL|TMPDIR|RANDOM|LINENO|"
    r"_|SECONDS|IFS|BASH_SOURCE|BASH_REMATCH|PIPESTATUS|OPTARG|OPTIND|UID|HOSTNAME|"
    r"MSYSTEM|MINGW_PREFIX|ProgramFiles.*|[0-9]+)$")


def strip_literals(script):
    # `${{ ... }}` is replaced before the shell runs; '...' is not expanded.
    script = re.sub(r"\$\{\{.*?\}\}", "X", script, flags=re.S)
    script = re.sub(r"'[^']*'", "''", script)
    return script


def assigned(script):
    names = set(re.findall(r"(?m)(?:^|[;&|({\s])(?:export\s+|local\s+|declare\s+(?:-\w+\s+)?)?"
                           r"([A-Za-z_]\w*)\+?=", script))
    names |= set(re.findall(r"\bfor\s+([A-Za-z_]\w*)\s+in\b", script))
    for m in re.finditer(r"\bread\s+((?:-\w+\s+)*)((?:[A-Za-z_]\w*\s*)+)", script):
        names |= set(m.group(2).split())
    for m in re.finditer(r"\b(?:while|until)\b[^\n]*\bread\s+(?:-\w+\s+)*([\w\s]+?)(?:;|\n|$)", script):
        names |= set(m.group(1).split())
    return names


def used(script):
    s = strip_literals(script)
    out = set()
    for m in re.finditer(r"\$\{([A-Za-z_]\w*)([^}]*)\}", s):
        rest = m.group(2)
        if rest[:2] in (":-", ":+", ":=", ":?") or rest[:1] in ("-", "+", "="):
            continue
        out.add(m.group(1))
    for m in re.finditer(r"\$([A-Za-z_]\w*)", s):
        out.add(m.group(1))
    return out


def main(paths):
    bad = 0
    for path in paths:
        wf = yaml.safe_load(open(path))
        wf_env = set((wf.get("env") or {}).keys())
        for jname, job in wf["jobs"].items():
            if (job.get("defaults") or {}).get("run", {}).get("shell", "bash") not in ("bash", "bash -e {0}"):
                job_shell_skip = True
            else:
                job_shell_skip = False
            job_env = set((job.get("env") or {}).keys())
            from_github_env = set()  # names earlier steps put in $GITHUB_ENV
            for i, st in enumerate(job.get("steps", [])):
                run = st.get("run")
                if not run:
                    continue
                shell = st.get("shell", "pwsh" if job_shell_skip else "bash")
                if shell.split()[0] in ("pwsh", "powershell", "cmd", "python"):
                    continue
                where = f"{path}: job {jname}, step {i + 1} ({st.get('name') or st.get('id') or '?'})"
                chk = subprocess.run(["bash", "-n"], input=strip_literals(run) if False else run,
                                     text=True, capture_output=True)
                if chk.returncode:
                    print(f"{where}: bash -n: {chk.stderr.strip()}")
                    bad += 1
                known = wf_env | job_env | from_github_env | set((st.get("env") or {}).keys())
                for n in sorted(used(run) - assigned(run) - known):
                    if KNOWN.match(n):
                        continue
                    print(f"{where}: ${n} is never set")
                    bad += 1
                from_github_env |= set(re.findall(
                    r"""(?m)["']?([A-Za-z_]\w*)=[^\n]*>>\s*["']?\$GITHUB_ENV""", run))
    print("lint-workflow-vars: %s" % ("FAILED, %d problem(s)" % bad if bad else "ok"))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]) if len(sys.argv) > 1 else 2)

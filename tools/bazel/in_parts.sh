#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
# in_parts.sh STEP...: runs a step of the prover, and starts it again when it takes too much of the machine's memory.
#
# The prover writes each part that it has checked to a folder beside its output, and reads that when it starts. It then
# holds much less than it held after checking the same parts. Bazel empties the folder before the first start, so all in
# it comes from these inputs, and the theorem is the same as that of a single run, byte for byte.
memory=$(awk '/^MemTotal/ { print $2 }' /proc/meminfo)
# A container may allow less: the first path is how the second version of cgroups says so, and the other the first's.
for file in $(awk -F: '
  $1 == 0 { print "/sys/fs/cgroup" $3 "/memory.max" }
  $2 == "memory" { print "/sys/fs/cgroup/memory" $3 "/memory.limit_in_bytes" }' /proc/self/cgroup); do
  most=$(cat "$file" 2>/dev/null)
  [[ $most =~ ^[0-9]{1,18}$ ]] && ((most / 1024 < memory)) && memory=$((most / 1024))
done
# Bazel's sandbox can hide a container's limit, so this leaves room for one that is a seventh lower than the machine's memory.
limit=$((memory * 78 / 100))

for ((at = 1; at < $#; at++)); do
  [ "${!at}" = --output ] && next=$((at + 1)) && folder=${!next}.cache
  [ "${!at}" = --threads ] && threads=$((at + 1))
done
before=-1
while :; do
  "$@" &
  step=$!
  stopped=
  while kill -0 $step 2>/dev/null; do
    sleep 0.5
    held=$(awk '/^VmRSS/ { print $2 }' /proc/$step/status 2>/dev/null)
    if ((${held:-0} > limit)); then
      kill -KILL $step
      stopped=1
    fi
  done
  wait $step
  code=$?
  # 137 without a limit of ours passed is the kernel's doing: other programs took what was left.
  if [ -z "$stopped" ] && ((code != 137)); then
    # Nothing reads the parts once the theorem is done, and they take more room than it does.
    ((code == 0)) && find "$folder" -mindepth 1 -delete
    exit $code
  fi
  parts=$(ls "$folder" | wc -l)
  if ((parts <= before)); then
    [ -n "$stopped" ] || [ "${!threads}" != 1 ] || exit $code
    # What is left needs more than that at once: first with one thread, so that it is one part at a time, then with more memory.
    if [ -n "$threads" ] && [ "${!threads}" != 1 ]; then
      set -- "${@:1:threads-1}" 1 "${@:threads+1}"
    else
      limit=$((limit * 115 / 100))
    fi
  fi
  before=$parts
done

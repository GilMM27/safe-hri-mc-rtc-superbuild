#!/bin/bash
set -eu
cd "$(dirname "$0")"
unset SMPLH_CACHE
export HOME="$PWD" XDG_CONFIG_HOME="$PWD/.config" CBSF_FIXTURE="$PWD/fixture.xml"
exec mc_mujoco --mujoco-config "$XDG_CONFIG_HOME/mc_rtc/mc_mujoco/mc_mujoco.yaml" "$@"

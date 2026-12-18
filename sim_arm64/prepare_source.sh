#!/bin/bash
set -eu
cd "$(dirname "$0")"
gpgv --keyring /usr/share/keyrings/ubuntu-archive-keyring.gpg metadata/*ubuntu-ports_dists_jammy_InRelease
grep -E '^ [0-9a-f]{64} +[0-9]+ universe/source/Sources.xz$' metadata/*ubuntu-ports_dists_jammy_InRelease | awk '{print $1"  metadata/Sources.xz"}' | sha256sum -c -
xzcat metadata/Sources.xz | sed -n '/^Package: gazebo$/,/^$/p' > metadata/gazebo_sources.txt
grep -E '^ [0-9a-f]{64} +[0-9]+ gazebo_' metadata/gazebo_sources.txt | awk '{print $1"  archives/"$3}' | sha256sum -c -
if [[ ! -e src/gazebo ]]; then dpkg-source --no-check -x archives/gazebo_11.10.2+dfsg-1.dsc src/gazebo; fi

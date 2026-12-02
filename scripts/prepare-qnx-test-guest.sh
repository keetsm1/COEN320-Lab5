#!/bin/sh
set -eu
# Run on macOS from my repos root. The temporary guest contains a test scenario.
docker exec qnx-host bash -lc 'mkdir -p /tmp/coen320-build-src'
docker cp Lab4_ATC qnx-host:/tmp/coen320-build-src/
docker cp Lab5_Computer qnx-host:/tmp/coen320-build-src/
docker cp Display qnx-host:/tmp/coen320-build-src/
docker exec qnx-host bash -lc '
set -e
source /root/qnx710/qnxsdp-env.sh
for project in Lab4_ATC Lab5_Computer Display; do
    make -C /tmp/coen320-build-src/$project all PLATFORM=x86_64
done
workdir=$(mktemp -d /tmp/coen320-image.XXXXXX)
mkdir -p "$workdir/files" "$workdir/guest"
cp /tmp/coen320-build-src/Lab4_ATC/build/x86_64-debug/Lab4_ATC_ARCH64 "$workdir/files/"
cp /tmp/coen320-build-src/Lab5_Computer/build/x86_64-debug/ATC_Computer "$workdir/files/"
cp /tmp/coen320-build-src/Display/build/x86_64-debug/Display "$workdir/files/"
# Start apart so the operator can choose when to demonstrate a collision warning.
printf "0 1 10000 10000 30000 100 0 0\n0 2 30000 10000 30000 100 0 0\n" > "$workdir/files/planes.txt"
cd "$workdir/guest"
mkqnximage --type=qemu --arch=x86_64 --ssh-ident=none --noprompt
printf "[type=dir dperms=755] lab\n[perms=755] lab/Lab4_ATC_ARCH64=%s/files/Lab4_ATC_ARCH64\n[perms=755] lab/ATC_Computer=%s/files/ATC_Computer\n[perms=755] lab/Display=%s/files/Display\n[perms=644] lab/planes.txt=%s/files/planes.txt\n" "$workdir" "$workdir" "$workdir" "$workdir" > local/snippets/data_files.custom
mkqnximage --build --noprompt
cp output/disk-qemu /tmp/coen320-ready-guest.img
'
docker cp qnx-host:/tmp/coen320-ready-guest.img /private/tmp/coen320-ready-guest.img
printf '\nGuest image ready: /private/tmp/coen320-ready-guest.img\n'

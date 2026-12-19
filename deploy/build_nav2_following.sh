#!/usr/bin/env bash
# Nav2 Following Server, pinned to the installed Jazzy stack's release.
set -eo pipefail
repo_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
base_prefix="${repo_dir}/runtime/deps/nav2-planner"
overlay_prefix="${repo_dir}/runtime/deps/nav2-following"
upstream_sha=f4108e5b1c2bce804a1aa0c7be6673a8eb4a1501
mkdir -p "${repo_dir}/tmp"
build_dir=$(mktemp -d "${repo_dir}/tmp/nav2_following_build.XXXXXX")
git init --quiet "${build_dir}/source"
git -C "${build_dir}/source" fetch --quiet --depth 1 \
  https://github.com/ros-navigation/navigation2.git "${upstream_sha}"
git -C "${build_dir}/source" checkout --quiet --detach FETCH_HEAD
test "$(git -C "${build_dir}/source" rev-parse HEAD)" = "${upstream_sha}"
git -C "${build_dir}/source" apply --check "${repo_dir}/deploy/nav2-following-completed-pose.patch"
git -C "${build_dir}/source" apply "${repo_dir}/deploy/nav2-following-completed-pose.patch"

source "${base_prefix}/setup.bash"
"${base_prefix}/bin/python" -m pip install --no-deps -r "${repo_dir}/deploy/following-requirements.txt"
export LD_LIBRARY_PATH="${overlay_prefix}/lib:${base_prefix}/lib:${LD_LIBRARY_PATH:-}"
for package in nav2_graceful_controller nav2_docking/opennav_docking_core \
               nav2_docking/opennav_docking nav2_following/opennav_following; do
  name=${package##*/}
  "${base_prefix}/bin/cmake" -S "${build_dir}/source/${package}" -B "${build_dir}/${name}" \
    -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS_RELEASE='-O2 -DNDEBUG' \
    -DCMAKE_C_COMPILER=/usr/bin/gcc -DCMAKE_CXX_COMPILER=/usr/bin/g++ \
    -DCMAKE_EXE_LINKER_FLAGS="-L${base_prefix}/lib" \
    -DCMAKE_SHARED_LINKER_FLAGS="-L${base_prefix}/lib" \
    -DPython3_EXECUTABLE="${base_prefix}/bin/python" \
    -DCMAKE_INSTALL_PREFIX="${overlay_prefix}" -DBUILD_TESTING=OFF
  nice -n 10 taskset -c 1 "${base_prefix}/bin/cmake" --build "${build_dir}/${name}" --parallel 1
  "${base_prefix}/bin/cmake" --install "${build_dir}/${name}"
  source "${overlay_prefix}/share/${name}/local_setup.bash"
done
printf '%s\n' "${upstream_sha}" > "${overlay_prefix}/upstream_revision"
sha256sum "${repo_dir}/deploy/nav2-following-completed-pose.patch" > "${overlay_prefix}/adaptation.sha256"
printf 'Installed Nav2 Following Server %s at %s\n' "${upstream_sha}" "${overlay_prefix}"

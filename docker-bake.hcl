# The project's image: <IMAGE>:jazzy-full (the <distro>-<target> name ./dev.sh build expects),
# docker/Dockerfile on the pinned h3ct0rdcc/ros2_dev:jazzy-full.
#
#   ./dev.sh build                                                        # this machine's arch
#   docker buildx bake --load --set '*.platform=linux/arm64' jazzy-full   # the same, by hand
#   docker buildx bake --push --set '*.tags=ghcr.io/h3ct0r/go2_vf_nav:jazzy-full'   # CI, both archs
#
# Run `vcs import src < go2_vf_nav.repos` first: the build reads the firmware's deps.repos and
# the workspace's package.xml files (see .dockerignore).

variable "IMAGE" {
  default = "go2_vf_nav"
}

# Registry build cache (CI pushes it; local builds read it when reachable)
variable "CACHE_IMAGE" {
  default = "ghcr.io/h3ct0r/go2_vf_nav"
}

# The base, pinned by digest (multi-arch index). Bump it on purpose, with the tag's docs.
variable "BASE_IMAGE" {
  default = "h3ct0rdcc/ros2_dev:jazzy-full@sha256:c3de6cbee7afc6c021606f0e0889a0ad99502a4e25c3692a9c17eae72619ffec"
}

group "default" {
  targets = ["jazzy-full"]
}

target "jazzy-full" {
  context    = "."
  dockerfile = "docker/Dockerfile"
  platforms  = ["linux/amd64", "linux/arm64"]
  args = {
    BASE_IMAGE = BASE_IMAGE
  }
  tags = ["${IMAGE}:jazzy-full", "${IMAGE}:jazzy"]
  cache-from = [
    "type=registry,ref=${CACHE_IMAGE}:buildcache-amd64",
    "type=registry,ref=${CACHE_IMAGE}:buildcache-arm64",
  ]
}

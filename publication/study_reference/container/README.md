# Rebuild the Linux study image

The experiments ran offline inside Docker Desktop using `pednav-hunavsim:v2-webots-runtime`. The image was built from Ubuntu 22.04, ROS 2 Humble, Webots R2025a and the HuNavSim v2 source. The build files here retain the executed recipe and pin the two Git dependencies to their observed revisions. [Observed image and engine](../docker-environment.json) · [Installed package versions](dependency-versions.json)

Prepare a directory called `build-context` with these inputs.

| Path | Input |
|---|---|
| `hunav_sim/` | [HuNavSim at 35c2d81](https://github.com/robotics-upo/hunav_sim/tree/35c2d81fc0e8166a3d124558fd718dd03e8a914c) |
| `wrapper/` | [Webots wrapper at 706907d](https://github.com/robotics-upo/hunav_webots_wrapper/tree/706907da4d4c47a3ec310425e38c8c50574a3406) |
| `webots-package/webots.deb` | [Official Webots R2025a amd64 Debian archive](https://github.com/cyberbotics/webots/releases/tag/R2025a), SHA-256 `6253d58c9b625a83ed7b62cd85a640fd0542d441c48d633a60932208b40b0657` |

Run these commands from this directory after preparing the input.

```sh
docker build --target webots \
  --build-context webots_pkg=./build-context/webots-package \
  -t pednav-hunavsim:v2-webots -f Dockerfile build-context
docker build -t pednav-hunavsim:v2-webots-runtime -f Dockerfile.runtime .
```

APT resolution can change over time. The recorded versions and image ID identify the environment used for the reported runs. The study's own instructions describe running the cases with the rebuilt image.

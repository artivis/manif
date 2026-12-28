# How to use Eigen3 v5 with Manif

This guide shows how to install Eigen3 v5 and build the `manif` project using it.

## How to install Eigen3 v5

Eigen is a header-only library,
but CMake's `find_package(Eigen3 REQUIRED)` requires a `Eigen3Config.cmake`.
Build and install Eigen to generate it:

```bash
curl -sL https://gitlab.com/libeigen/eigen/-/archive/5.0.0/eigen-5.0.0.tar.gz | tar -xzf -
cd eigen-5.0.0
cmake -S . -B build
cmake --install build
```

The latter may require `sudo` to install Eigen3 at a system path (by default on UNIX `/usr/local`).

---

## How to build Manif with Eigen3 5

`manif` uses CMake's `find_package(Eigen3 REQUIRED)` to locate Eigen.
To force CMake to use your custom Eigen 5 installation instead of a system one, set `Eigen3_DIR` to point directly to the config file:

```bash
cmake -S . -B build -DEigen3_DIR=~/eigen5/install/share/eigen3/cmake
cmake --build build
```

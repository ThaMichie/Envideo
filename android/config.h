/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * envideo's build configuration for LineageOS (tegra-x1-lineage, lineage/external-envideo):
 * what meson generates for -Dnvgpu=enabled -Dtegra-drm=true. The nvgpu backend runs
 * through TegraDRM alone when there is no /dev/nvmap (envideo patch 0001).
 */
#pragma once

#define CONFIG_NVGPU

#undef CONFIG_NVIDIA

#define CONFIG_TEGRA_DRM

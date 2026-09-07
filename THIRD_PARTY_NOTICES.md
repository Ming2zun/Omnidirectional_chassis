# Third-party notices

The repository's top-level Apache-2.0 license applies to project-owned code. Third-party source and assets keep their original licenses; this file does not replace their copyright notices.

| Component | Location / source | License |
| --- | --- | --- |
| KISS-ICP | `ros_ws/src/cotton_sim_slam/vendor/kiss_icp`, https://github.com/PRBonn/kiss-icp | MIT; retained source headers and `vendor/KISS-ICP-LICENSE` |
| Sophus headers | `ros_ws/src/cotton_sim_slam/vendor/sophus` | MIT-style; see `vendor/Sophus-LICENSE` |
| robin-map headers | `ros_ws/src/cotton_sim_slam/vendor/tsl` | MIT; see `vendor/robin-map-LICENSE` |
| KISS-ICP build support files | `vendor/kiss_icp/3rdparty` | Preserve accompanying license files; the CottonSim wrapper uses system Eigen/TBB/fmt |
| Soil textures and sky HDR | `simworld/public/assets/farm` | CC0; provenance and original URLs in `SOURCES.md` |
| JavaScript dependencies | `simworld/package.json` and `pnpm-lock.yaml` | Respective upstream licenses, supplied with installed packages |
| ROS/system dependencies | ROS package manifests | Respective upstream licenses; not bundled as binaries |

The KISS-ICP snapshot is recorded from a local checkout at commit `1ffa7d7512f10bfc8b1185095011fa31184019e3` with local PosePrior changes. The wrapper adds RTK priors, planar correction bounds and CottonSim scene-reset handling. It does not provide independent GNSS-denied SLAM.

The RViz `test_c/LineDrawTool` was adapted from the existing KaiwuOS-Control-H project. Its package name and plugin identity are retained for compatibility. The four-wheel message layout follows the existing four-wheel controller interface.

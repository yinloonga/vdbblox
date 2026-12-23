// vbx_dump <tsdf.vxblx> <esdf.vxblx> <prefix>: writes <prefix>_tsdf.bin (x y z distance weight) and
// <prefix>_esdf.bin (x y z distance occupied), the same layout as vdbblox_eval. A voxel counts as
// occupied when |tsdf| <= 0.865 voxel sizes (the rule of both Voxfield and VDBblox).
#include <cmath>
#include <fstream>
#include <iostream>
#include <string>

#include <voxblox/core/layer.h>
#include <voxblox/core/voxel.h>
#include <voxblox/io/layer_io.h>

using voxblox::EsdfVoxel;
using voxblox::Layer;
using voxblox::TsdfVoxel;

template <typename V, typename F>
size_t dump(const Layer<V>& layer, const std::string& path, F fn) {
  std::ofstream f(path, std::ios::binary);
  voxblox::BlockIndexList blocks;
  layer.getAllAllocatedBlocks(&blocks);
  size_t n = 0;
  for (const auto& b : blocks) {
    const auto& block = layer.getBlockByIndex(b);
    for (size_t i = 0; i < block.num_voxels(); ++i) {
      const voxblox::Point p = block.computeCoordinatesFromLinearIndex(i);
      float row[5] = {p.x(), p.y(), p.z(), 0.f, 0.f};
      if (!fn(block.getVoxelByLinearIndex(i), p, row)) continue;
      f.write(reinterpret_cast<const char*>(row), sizeof(row));
      ++n;
    }
  }
  return n;
}

int main(int argc, char** argv) {
  if (argc != 4) return 2;
  Layer<TsdfVoxel>::Ptr tsdf;
  Layer<EsdfVoxel>::Ptr esdf;
  if (!voxblox::io::LoadLayer<TsdfVoxel>(argv[1], true, &tsdf)) return 1;
  if (!voxblox::io::LoadLayer<EsdfVoxel>(argv[2], true, &esdf)) {
    // LoadLayer also fails on a layer without blocks (ESDF updates switched off): go on with an empty one.
    esdf.reset(new Layer<EsdfVoxel>(tsdf->voxel_size(), tsdf->voxels_per_side()));
  }
  const std::string prefix(argv[3]);
  const float vs = tsdf->voxel_size();
  const size_t nt = dump(*tsdf, prefix + "_tsdf.bin", [](const TsdfVoxel& v, const voxblox::Point&, float* r) {
    r[3] = v.distance;
    r[4] = v.weight;
    return v.weight > 1e-6f;
  });
  const size_t ne = dump(*esdf, prefix + "_esdf.bin", [&](const EsdfVoxel& v, const voxblox::Point& p, float* r) {
    r[3] = v.distance;
    const TsdfVoxel* t = tsdf->getVoxelPtrByCoordinates(p);
    r[4] = (t != nullptr && t->weight > 1e-4f && std::abs(t->distance) <= 0.865f * vs) ? 1.f : 0.f;
    return v.observed;
  });
  std::cout << "[dump] tsdf voxels " << nt << " esdf voxels " << ne << " layer memory MB tsdf "
            << tsdf->getMemorySize() / 1e6 << " esdf " << esdf->getMemorySize() / 1e6 << std::endl;
  return 0;
}

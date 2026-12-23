// With LOCKSTEP_BAG set, the node reads that bag itself: every cloud is integrated completely before the
// next one, and the ESDF is updated after every LOCKSTEP_N clouds while nothing else runs, so that its
// time does not depend on playback speed or on the TSDF threads. It then stops by itself.
//
// Replication node. It builds the same VDBbloxNode as app/run.cpp; on SIGINT it waits for the
// cloud queue to drain, runs the last ESDF update and writes to $OUT_PREFIX:
//   _tsdf.bin  float32 x y z tsdf weight           (active TSDF voxels, world frame, voxel centres)
//   _esdf.bin  float32 x y z distance occupied     (ESDF voxels with a finite distance)
//   _mesh_upstream.bin / _mesh_fixed.bin           vertices + faces of the two meshes
// "upstream" calls TSDFMap::ExtractTriangleMesh; "fixed" is the same marching cubes, but reads the
// value of each cube corner (upstream reads the value of corner 0 for all eight).
#include <signal.h>
#include <sys/resource.h>
#include <unistd.h>

#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <map>
#include <string>
#include <thread>
#include <vector>

#include <rosbag/bag.h>
#include <rosbag/view.h>

#include "VDBbloxNode.h"
#include "tools/MarchingCubesConst.h"
#include "tools/Timing.h"
#include "tools/common.h"

namespace {
volatile sig_atomic_t g_stop = 0;
void onSignal(int) { g_stop = 1; }

using Mesh = std::pair<std::vector<Eigen::Vector3f>, std::vector<Eigen::Vector3i>>;

Mesh fixedMesh(const vdbblox_core::TSDFMap& map, float min_weight) {
    static const int kShift[8][3] = {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0},
                                     {0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1}};
    const double vs = map.tsdf_cfg_.voxel_size_;
    Mesh out;
    std::map<std::array<int, 4>, int> index;
    auto acc = map.pTSDFVDBGrid_->getConstAccessor();
    for (auto it = map.pTSDFVDBGrid_->cbeginValueOn(); it; ++it) {
        const openvdb::Coord c = it.getCoord();
        double f[8];
        int cube = 0;
        bool valid = true;
        for (int i = 0; i < 8 && valid; ++i) {
            const openvdb::Coord k = c.offsetBy(kShift[i][0], kShift[i][1], kShift[i][2]);
            const auto& v = acc.getValue(k);
            valid = acc.isValueOn(k) && v.weight > 0.0f && v.weight >= min_weight;
            f[i] = v.tsdf;
            if (f[i] < 0.0) cube |= 1 << i;
        }
        if (!valid || cube == 0 || cube == 255) continue;
        int edge[12] = {0};
        for (int i = 0; i < 12; ++i) {
            if (!(edge_table[cube] & (1 << i))) continue;
            const Eigen::Vector4i e = Eigen::Vector4i(c.x(), c.y(), c.z(), 0) + edge_shift[i];
            const auto res = index.emplace(std::array<int, 4>{e(0), e(1), e(2), e(3)}, out.first.size());
            edge[i] = res.first->second;
            if (!res.second) continue;
            Eigen::Vector3f p(vs * (0.5 + e(0)), vs * (0.5 + e(1)), vs * (0.5 + e(2)));
            const double f0 = std::abs(f[edge_to_vert[i][0]]), f1 = std::abs(f[edge_to_vert[i][1]]);
            p(e(3)) += f0 * vs / (f0 + f1);
            out.first.push_back(p);
        }
        for (int i = 0; tri_table[cube][i] != -1; i += 3)
            out.second.emplace_back(edge[tri_table[cube][i]], edge[tri_table[cube][i + 2]], edge[tri_table[cube][i + 1]]);
    }
    return out;
}

void writeMesh(const std::string& path, const Mesh& m, const Eigen::Vector3f& offset) {
    std::ofstream f(path, std::ios::binary);
    const int n[2] = {static_cast<int>(m.first.size()), static_cast<int>(m.second.size())};
    f.write(reinterpret_cast<const char*>(n), sizeof(n));
    for (const auto& v : m.first) {
        const Eigen::Vector3f p = v - offset;
        f.write(reinterpret_cast<const char*>(p.data()), 12);
    }
    for (const auto& t : m.second) f.write(reinterpret_cast<const char*>(t.data()), 12);
}
void lockstep(vdbblox_node::VDBbloxNode& node, ros::NodeHandle& nh, const std::string& path, std::size_t every) {
    auto& tsdf = *node.pTSDFMap_;
    std::string tf_topic;
    nh.getParam("/tf_topic", tf_topic);
    ros::Publisher pub = nh.advertise<geometry_msgs::TransformStamped>(tf_topic, 1000);
    while (ros::ok() && pub.getNumSubscribers() == 0) usleep(10000);
    rosbag::Bag bag(path);
    rosbag::View clouds(bag, rosbag::TopicQuery(node.node_cfg_.pcl_topic_));
    rosbag::View poses(bag, rosbag::TopicQuery(tf_topic));
    auto pose = poses.begin();
    std::size_t n = 0;
    for (const auto& m : clouds) {
        if (g_stop) break;
        const auto cloud = m.instantiate<sensor_msgs::PointCloud2>();
        for (; pose != poses.end(); ++pose) {  // poses up to 0.1 s after the cloud, for the interpolation
            const auto p = pose->instantiate<geometry_msgs::TransformStamped>();
            pub.publish(*p);
            if (p->header.stamp > cloud->header.stamp + ros::Duration(0.1)) { ++pose; break; }
        }
        usleep(20000);
        tsdf.IntegrateROSInterval(*cloud);
        for (int i = 0; tsdf.cnt_pop_ < tsdf.cnt_push_ && i < 60000 && !g_stop; ++i) usleep(1000);
        if (++n % every || !node.node_cfg_.updateESDF_) continue;
        usleep(20000);
        { std::lock_guard<std::mutex> wait_free_space(tsdf.mtx_freespace_tsdf_); }
        node.pESDFMap_->Integrate(ros::TimerEvent());
    }
}
}  // namespace

int main(int argc, char** argv) {
    ros::init(argc, argv, "vdbblox_rosnode", ros::init_options::NoSigintHandler);
    signal(SIGINT, onSignal);
    ros::NodeHandle nh("~");
    auto node = std::make_shared<vdbblox_node::VDBbloxNode>(nh);
    ros::AsyncSpinner spinner(std::max(1, vdbblox_tools::getMaxNumIdealThreads()));
    spinner.start();
    if (const char* bag = std::getenv("LOCKSTEP_BAG")) {
        const char* every = std::getenv("LOCKSTEP_N");
        lockstep(*node, nh, bag, every ? std::atoi(every) : 10);
    } else {
        while (!g_stop && ros::ok()) usleep(100000);
    }

    auto& tsdf = *node->pTSDFMap_;
    auto& esdf = *node->pESDFMap_;
    // Drain the cloud queue (give up when it stops moving for 30 s).
    std::size_t last = tsdf.cnt_pop_;
    for (int idle = 0; tsdf.cnt_pop_ < tsdf.cnt_push_ && idle < 300; ++idle) {
        tsdf.cv_integrate_.notify_one();
        usleep(100000);
        if (tsdf.cnt_pop_ != last) { last = tsdf.cnt_pop_; idle = 0; }
    }
    spinner.stop();
    usleep(500000);
    const char* env = std::getenv("OUT_PREFIX");
    const std::string prefix = env ? env : "vdbblox";
    if (node->node_cfg_.updateESDF_) esdf.Integrate(ros::TimerEvent());
    std::cout << "\n[eval] final timings\n";
    vdbblox_tools::Timing::Print(std::cout, "final");

    const auto& cfg = tsdf.tsdf_cfg_;
    const Eigen::Vector3f offset(cfg.offset_x_, cfg.offset_y_, cfg.offset_z_);
    const auto centre = [&](const openvdb::Coord& c) {
        return Eigen::Vector3f(((Eigen::Vector3f(c.x(), c.y(), c.z()).array() + 0.5f) * cfg.voxel_size_).matrix() - offset);
    };
    std::size_t n_tsdf = 0, n_esdf = 0, n_occ = 0;
    {
        std::ofstream f(prefix + "_tsdf.bin", std::ios::binary);
        for (auto it = tsdf.pTSDFVDBGrid_->cbeginValueOn(); it; ++it) {
            const auto p = centre(it.getCoord());
            const float row[5] = {p.x(), p.y(), p.z(), it->tsdf, it->weight};
            f.write(reinterpret_cast<const char*>(row), sizeof(row));
            ++n_tsdf;
        }
    }
    {
        std::ofstream f(prefix + "_esdf.bin", std::ios::binary);
        for (auto it = esdf.pESDFVDBGrid_->cbeginValueOn(); it; ++it) {
            if (it->occupied) ++n_occ;
            if (it->coc_idx == UINT_MAX) continue;  // never reached by the propagation
            const auto p = centre(it.getCoord());
            const float row[5] = {p.x(), p.y(), p.z(), it->raw_distance, it->occupied ? 1.0f : 0.0f};
            f.write(reinterpret_cast<const char*>(row), sizeof(row));
            ++n_esdf;
        }
    }
    const float min_w = node->node_cfg_.min_weight_;
    const auto up = tsdf.ExtractTriangleMesh(node->node_cfg_.fill_holes_, min_w);
    const Mesh upstream{std::get<0>(up), std::get<1>(up)};
    const char* mw = std::getenv("MESH_MIN_WEIGHT");
    const Mesh fixed = fixedMesh(tsdf, mw ? static_cast<float>(std::atof(mw)) : min_w);
    writeMesh(prefix + "_mesh_upstream.bin", upstream, offset);
    writeMesh(prefix + "_mesh_fixed.bin", fixed, offset);

    struct rusage ru;
    getrusage(RUSAGE_SELF, &ru);
    std::printf("\n[eval] clouds received=%zu queued=%zu integrated=%zu\n", tsdf.cnt_queue_, tsdf.cnt_push_, tsdf.cnt_pop_);
    std::printf("[eval] tsdf_voxels=%zu esdf_voxels_with_distance=%zu esdf_active=%zu esdf_occupied=%zu\n", n_tsdf, n_esdf,
                static_cast<std::size_t>(esdf.pESDFVDBGrid_->activeVoxelCount()), n_occ);
    std::printf("[eval] grid_memory_MB tsdf=%.1f esdf=%.1f peak_rss_MB=%.1f\n", tsdf.pTSDFVDBGrid_->memUsage() / 1e6,
                esdf.pESDFVDBGrid_->memUsage() / 1e6, ru.ru_maxrss / 1e3);
    std::printf("[eval] mesh upstream: vertices=%zu faces=%zu\n", upstream.first.size(), upstream.second.size());
    std::printf("[eval] mesh fixed: vertices=%zu faces=%zu\n[eval] DONE\n", fixed.first.size(), fixed.second.size());
    std::fflush(stdout);
    // The upstream threads are never joined, so a normal return would end in std::terminate.
    _exit(0);
}

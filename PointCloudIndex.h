#pragma once

#include <cstdint>
#include <boost/filesystem.hpp>//boost::filesystem 用来处理磁盘路径
#include <Eigen/Core>//`Eigen::Vector3d` 用来表示三维边界坐标
#include <pcl/point_types.h>//提供 提供 pcl::PointCloud
#include <pcl/outofcore/outofcore_impl.h>//提供外存八叉树

class PointCloudIndex
{
private:
    using DiskContainer =
        pcl::outofcore::OutofcoreOctreeDiskContainer<pcl::PointXYZ>;
    //如果是OutofcoreOctreeRamContainer就是放内存
    using Octree =
        pcl::outofcore::OutofcoreOctreeBase<DiskContainer, pcl::PointXYZ>;

    Octree tree;

public:

    using PointVector = Octree::AlignedPointTVector;//给查询结果起公有别名

    // 查询指定范围和深度的点云
    PointVector queryPoints(
        const Eigen::Vector3d& boxMin,
        const Eigen::Vector3d& boxMax,
        std::uint64_t depth) const;

    // 构造函数，打开已有索引
    explicit PointCloudIndex(
        const boost::filesystem::path& indexFile);

    // 创建外存八叉树索引
    static int buildIndex(
        const char* lasPath,
        const boost::filesystem::path& indexDir);


    // 获取八叉树最大深度
    std::uint64_t getDepth() const;

    // 获取八叉树边界框
    bool getBoundingBox(
        Eigen::Vector3d& boxMin,
        Eigen::Vector3d& boxMax) const;
};
#include <iostream>  //供 std::cout 和 std::cerr，用来向控制台输出信息
#include <lasreader.hpp>  //提供打开和读取 LAS 文件的工具
#include <pcl/console/print.h>  //提供pcl自己的打印函数

#include <cstddef>//需要用到std::size_t，这里用它表示容器的大小
#include <cstdint>
#include <pcl/point_cloud.h>//提供 pcl::PointXYZ
#include <pcl/point_types.h>//提供 提供 pcl::PointCloud

#include <boost/filesystem.hpp>//boost::filesystem 用来处理磁盘路径
#include <Eigen/Core>//`Eigen::Vector3d` 用来表示三维边界坐标
#include <pcl/outofcore/outofcore_impl.h>//提供外存八叉树

#include "PointCloudIndex.h"//自己写的索引建树类

int main()
{
	const char* lasPath = R"(D:\LAS\13_217966_218065_Ocean_proj.las)";
	const boost::filesystem::path indexDir(
		R"(D:\LAS\OutofcoreIndex\PointCloudIndexPractice_13_LOD)");

	const auto indexFile = indexDir / "tree.oct_idx";

	if (!boost::filesystem::exists(indexFile))//索引不存在时建树，索引存在时跳过
	{
		if (PointCloudIndex::buildIndex(lasPath, indexDir) != 0)
		{
			return 1;
		}
	}

	PointCloudIndex index(indexFile);

	Eigen::Vector3d boxMin;
	Eigen::Vector3d boxMax;
	if (!index.getBoundingBox(boxMin, boxMax))
	{
		std::cerr << "Failed to get bounding box.\n";
		return 1;
	}
	//按深度查询点云
	for (std::uint64_t depth = 0; depth <= index.getDepth(); ++depth)//循环输出每层深度对应的点数
	{
		const auto points = index.queryPoints( boxMin, boxMax, depth);
		std::cout << "Depth " << depth << ": "
			<< points.size() << " points\n";
	}

	return 0;
}